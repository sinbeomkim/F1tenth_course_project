#!/usr/bin/env python3
"""
인지: 카메라 영상에서 바닥의 노란 테이프 차선을 찾아 차선 중앙선을 발행한다.

입력   /flir_camera/image_raw        sensor_msgs/Image   카메라 (FLIR Blackfly S, bayer_rggb8. 다른 이름이면 launch의 image_topic 인자)
출력   /perception/lane_center       nav_msgs/Path       차선 중앙선. frame base_link, stamp = 영상 시각.
                                                         차선을 찾은 프레임에서만 발행한다.

처리 순서
    1. mask    노란색만 남긴다 (yellow_mask, HSV)
    2. ground  테이프 덩어리마다 바닥 좌표 [m]로 옮긴다 (ground_lines, 바닥 보정 호모그래피)
    3. center  좌/우 선을 나눠 맞추고 중앙선을 만든다 (fit_center)

바닥 좌표는 base_link(뒷바퀴 축 중심) 기준, x 앞, y 왼쪽 [m]이다. 보정점을 처음부터
이 좌표로 재면 카메라 장착 위치를 따로 몰라도 된다 (docs/calibration.md 2장).
YOLO 등으로 바꿀 때는 yellow_mask만 바꾸면 된다. 뒤 단계는 마스크만 받는다.
"""

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from f1_perception.tape_model import TapeModel

STRAIGHT = np.poly1d([0.0])


# =====================================================================
# 계산 (ROS 없음, test/test_lane_detection.py가 직접 부른다)
# =====================================================================

def ground_homography(calib_pixels, calib_ground) -> np.ndarray:
    """보정 4점(픽셀 u,v 8개 / 바닥 x,y 8개)으로 픽셀 → 바닥 [m] 호모그래피."""
    return cv2.getPerspectiveTransform(np.float32(calib_pixels).reshape(4, 2),
                                       np.float32(calib_ground).reshape(4, 2))


def yellow_mask(bgr: np.ndarray, low, high) -> np.ndarray:
    """HSV 범위 [low, high] 안의 픽셀만 255인 마스크. OpenCV는 H 0~180, S/V 0~255."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    return cv2.inRange(hsv, np.array(low, np.uint8), np.array(high, np.uint8))


def ground_lines(mask: np.ndarray, homography: np.ndarray, stride: int = 4, min_area: int = 50) -> list:
    """
    마스크의 노란 덩어리(테이프 한 줄)마다 바닥 좌표 (N, 2) [m] 배열 하나.

    덩어리는 원본 해상도에서 나누고, 점은 stride 픽셀마다 하나만 쓴다. min_area 픽셀보다
    작은 덩어리는 반사나 잡티로 버린다. 지평선 위 픽셀은 차 뒤쪽 좌표로 가서 앞쪽 거리
    범위에서 걸러진다.

    shortcut: 두 테이프가 화면 먼 쪽에서 한 덩어리로 붙으면 한쪽 선으로 몰린다. 실차
    화면에서 그렇게 보이면 view_max_m보다 위쪽 행을 마스크에서 지운 뒤 나눈다.
    """
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    sampled = labels[::stride, ::stride]
    lines = []
    for k in range(1, count):
        if stats[k, cv2.CC_STAT_AREA] < min_area:
            continue
        v, u = np.nonzero(sampled == k)
        if len(u):
            pixels = np.stack([u, v], axis=1).astype(np.float32) * stride
            lines.append(cv2.perspectiveTransform(pixels[None], homography)[0].astype(float))
    return lines


def fit_center(lines: list, previous: np.poly1d, lane_width_m: float, view_range, min_points: int = 20,
               steady: bool = True):
    """
    테이프 덩어리들로 차선 중앙선 y = c(x)를 맞춘다. 못 맞추면 None.

    덩어리마다 차에 가장 가까운 끝이 직전 중앙선의 왼쪽인지 오른쪽인지로 나눈다. 점
    하나하나를 나누면 커브의 먼 쪽에서 오른쪽 선이 y > 0으로 넘어와 왼쪽으로 잘못 나뉘지만,
    가까운 끝은 커브에서도 제 쪽에 있다. 그 끝이 중앙선에서 차선 폭보다 멀면 차선 밖
    물체로 본다. 선마다 다항식을 맞추고 차선 폭의 절반만큼 안쪽으로 옮겨 중앙선 후보로
    쓴다. 둘 다 있으면 평균, 커브에서 한쪽만 보이면 그 한쪽만 쓴다.
    """
    sides = {1: [], -1: []}
    for points in lines:
        x, y = points[:, 0], points[:, 1]
        keep = np.isfinite(x) & np.isfinite(y) & (x > view_range[0]) & (x < view_range[1])
        if np.count_nonzero(keep) < min_points:
            continue
        x, y = x[keep], y[keep]
        i = int(np.argmin(x))
        # 직전 중앙선이 한 번 튀면 바깥 테이프를 반대쪽 선으로 보고 거꾸로 꺾는다 (2026-12-03 B_4). 차 앞 0.15 m 안으로 묶는다
        reference = previous(x[i])
        offset = y[i] - (np.clip(reference, -0.15, 0.15) if steady else reference)
        if abs(offset) <= lane_width_m:
            sides[1 if offset > 0 else -1].append((x, y))

    candidates = []
    for sign, parts in sides.items():
        if parts:
            xs = np.concatenate([p[0] for p in parts])
            ys = np.concatenate([p[1] for p in parts])
            # 앞뒤로 짧게 보이면 2차 곡선이 튄다. 0.4 m보다 짧으면 직선으로 맞춘다.
            degree = 2 if np.ptp(xs) > 0.4 else 1
            line = np.poly1d(np.polyfit(xs, ys, degree))
            # 선에 직각으로 옮긴다. 옆으로만 옮기면 커브에서 중앙선이 바깥 테이프에 붙어 늦게 꺾는다 (2026-12-03 B_1)
            u = np.linspace(xs.min(), xs.max(), 30)
            slope = line.deriv()(u)
            shift = sign * lane_width_m / 2 / np.hypot(1.0, slope)
            x_center = u + shift * slope
            if steady and np.ptp(x_center) < 0.5:      # 짧은 구간에 2차를 맞추면 구간 밖이 크게 튄다
                degree = 1
            candidates.append(np.poly1d(np.polyfit(x_center, line(u) - shift, degree)))
    if not candidates:
        return None
    return sum(candidates[1:], candidates[0]) / len(candidates)


def tape_length(lines, view_range) -> float:
    """보이는 테이프 중 가장 긴 조각의 길이 [m]."""
    longest = 0.0
    for points in lines:
        points = points[(points[:, 0] > view_range[0]) & (points[:, 0] < view_range[1])]
        if len(points) >= 8:
            longest = max(longest, float(np.hypot(*np.diff(np.percentile(points, [2, 98], axis=0), axis=0)[0])))
    return longest


def detect_center(bgr, homography, previous, p, model=None, start_m=0.0) -> np.poly1d:
    """영상 한 장 → 중앙선 (못 찾으면 None). p는 노드 파라미터 dict."""
    mask = model.mask(bgr) if model else yellow_mask(bgr, p['hsv_low'], p['hsv_high'])
    lines = ground_lines(mask, homography, p['mask_stride_px'], p['min_blob_area_px'])
    if start_m and tape_length(lines, (p['view_min_m'], p['view_max_m'])) < start_m:
        return None                 # 라이다 구간에 붙은 짧은 테이프 조각
    return fit_center(lines, previous, p['lane_width_m'], (p['view_min_m'], p['view_max_m']),
                      p['min_lane_points'], p.get('steady_center', True))


# =====================================================================
# 노드
# =====================================================================

PARAMS = {
    'hsv_low': [18, 50, 120],      # 수업(IRCV 3주차) 실제 테이프 값
    'hsv_high': [36, 255, 255],
    'model_path': '',
    'calib_pixels': [0.0] * 8,
    'calib_ground': [0.0] * 8,
    'lane_width_m': 0.80,
    'view_min_m': 0.35,
    'view_max_m': 1.60,
    'mask_stride_px': 4,
    'min_blob_area_px': 50,
    'min_lane_points': 20,
    'steady_center': True,         # 중앙선이 튀어도 테이프 좌우를 안 뒤집는다. race.launch.py direction:=cw는 끈다 (B_2 설정)
    'path_points': 20,
    'lost_reset_s': 0.5,
    'start_tape_m': 0.10,          # 새로 차선을 잡을 때는 테이프가 이보다 길어야 한다 (카메라 구간 시작 조건)
}


class LaneDetectionNode(Node):

    def __init__(self):
        super().__init__('lane_detection')
        self.p = declare_params(self, PARAMS)
        if not any(self.p['calib_pixels']) or not any(self.p['calib_ground']):
            self.get_logger().fatal('calib_pixels/calib_ground가 비어 있다. 카메라 바닥 보정 필요 (docs/calibration.md 2장)')
            raise SystemExit(1)
        self.homography = ground_homography(self.p['calib_pixels'], self.p['calib_ground'])
        self.model = TapeModel(self.p['model_path']) if self.p['model_path'] else None
        self.bridge = CvBridge()
        self.center = STRAIGHT          # 직전 중앙선 (좌/우 선을 나누는 기준)
        self.last_found_s = None

        self.pub_center = self.create_publisher(Path, '/perception/lane_center', 10)
        self.create_subscription(Image, '/flir_camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_image(self, msg):
        now_s = self.get_clock().now().nanoseconds * 1e-9
        start = self.last_found_s is None or now_s - self.last_found_s > self.p['lost_reset_s']
        if start:
            self.center = STRAIGHT      # 오래 놓쳤으면 정면 기준으로 다시 나눈다
        center = detect_center(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), self.homography, self.center, self.p, self.model,
                               self.p['start_tape_m'] if start else 0.0)
        if center is None:
            return
        self.center, self.last_found_s = center, now_s
        xs = np.linspace(self.p['view_min_m'], self.p['view_max_m'], self.p['path_points'])
        path = Path()
        path.header.stamp = msg.header.stamp
        path.header.frame_id = 'base_link'
        for x, y in zip(xs, center(xs)):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.pub_center.publish(path)


def declare_params(node: Node, defaults: dict) -> dict:
    """
    파라미터를 dynamic typing으로 선언하고 기본값 타입으로 바꿔 dict로 돌려준다.
    yaml에 2.0 대신 2를 써도 '타입이 다르다'며 노드가 죽지 않게 하려는 것이다.
    """
    out = {}
    for name, default in defaults.items():
        value = node.declare_parameter(name, default, ParameterDescriptor(dynamic_typing=True)).value
        out[name] = [type(default[0])(v) for v in value] if isinstance(default, list) else type(default)(value)
    return out


def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
