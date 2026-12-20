#!/usr/bin/env python3
"""
인지: 카메라 영상에서 바닥의 노란 테이프 차선을 찾아 차선 중앙선 발행.

입력   /flir_camera/image_raw        sensor_msgs/Image   카메라 (FLIR Blackfly S, bayer_rggb8)
출력   /perception/lane_center       nav_msgs/Path       차선 중앙선. frame base_link, stamp = 영상 시각. 찾은 프레임에서만 발행

처리 순서
    1. mask    테이프 마스크 (학습 모델 TapeModel, 없으면 HSV yellow_mask)
    2. ground  테이프 덩어리마다 바닥 좌표 [m]로 변환 (ground_lines, 호모그래피)
    3. center  좌/우 테이프를 나누고 중앙선 생성 (fit_center)

바닥 좌표: base_link(뒷바퀴 축 중심) 기준, x 앞, y 왼쪽 [m] (docs/calibration.md 2장).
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

STRAIGHT = np.array([[0.0, 0.0], [5.0, 0.0]])     # 정면 직선 중앙선 (점들, base_link)


# =====================================================================
# 계산 (ROS 없음, test/test_lane_detection.py에서 직접 호출)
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
    점은 stride 픽셀마다 하나, min_area 픽셀보다 작은 덩어리는 잡티로 제외.

    shortcut: 두 테이프가 화면 먼 쪽에서 한 덩어리로 붙으면 한쪽 선으로 몰림.
    그런 경우가 생기면 view_max_m보다 위쪽 행을 마스크에서 지운 뒤 나누기.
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


def center_y(center: np.ndarray, x):
    """중앙선에서 앞 x [m]의 y. x가 커지는 앞부분만 사용 (커브에서 옆으로 도는 뒷부분은 x로 못 찾음)."""
    turn = np.flatnonzero(np.diff(center[:, 0]) <= 0)
    near = center[:turn[0] + 1] if len(turn) else center
    return np.interp(x, near[:, 0], near[:, 1])


def tape_path(points: np.ndarray, step: float = 0.05) -> np.ndarray:
    """
    테이프 한 줄의 점들 → 차에 가까운 끝부터 테이프를 따라 약 step 간격으로 늘어선 점 (M, 2).

    점을 step 칸으로 묶고, 한쪽 끝에서 이웃 칸을 따라 몇 칸째인지 세어 같은 칸째끼리 평균 (테이프 폭 방향이 한 점으로).
    서로 이어진 칸이 가장 많은 무리만 사용 (범퍼 앞 작은 노란 조각 제외).
    """
    _, inverse = np.unique(np.floor(points / step).astype(int), axis=0, return_inverse=True)
    inverse = inverse.ravel()
    cells = np.stack([np.bincount(inverse, points[:, k]) for k in (0, 1)], axis=1) / np.bincount(inverse)[:, None]
    gap = cells[:, None] - cells[None]
    linked = np.hypot(gap[..., 0], gap[..., 1]) < 2.5 * step

    def hops_from(i):
        hops = np.full(len(cells), -1)
        hops[i], front = 0, [i]
        while len(front):
            front = np.flatnonzero(linked[front].any(axis=0) & (hops < 0))
            hops[front] = hops.max() + 1
        return hops

    largest, seen = np.zeros(len(cells), bool), np.zeros(len(cells), bool)
    while not seen.all():
        group = hops_from(int(np.argmin(seen))) >= 0
        seen |= group
        if group.sum() > largest.sum():
            largest = group
    a = int(np.argmax(hops_from(int(np.argmax(largest)))))
    from_a = hops_from(a)
    b = int(np.argmax(from_a))
    hops = from_a if np.hypot(*cells[a]) <= np.hypot(*cells[b]) else hops_from(b)
    return np.array([cells[hops == h].mean(axis=0) for h in range(hops.max() + 1)])


def fit_center(lines: list, previous: np.ndarray, lane_width_m: float, view_range, min_points: int = 20,
               steady: bool = True):
    """
    테이프 덩어리들 → 차선 중앙선 (차에 가까운 쪽부터 늘어선 점 (N, 2)). 못 만들면 None.

    1. 덩어리마다 테이프를 따라 줄 세움 (tape_path)
    2. 좌/우 구분: 차에 가까운 끝이 직전 중앙선의 왼쪽인지 오른쪽인지 (커브 먼 쪽에서도 가까운 끝은 제 쪽에 있음).
       중앙선에서 차선 폭보다 멀면 차선 밖 물체로 제외. 이미 나눈 테이프의 먼 끝에서 차선 폭 절반 안이면
       같은 테이프가 이어진 것 (급커브에서 마스크가 끊긴 경우)
    3. 테이프 점마다 테이프에 수직으로 차선 폭 절반만큼 안쪽으로 옮긴 점이 중앙선 후보.
       y = f(x) 곡선 하나로는 차 앞을 가로지르는 커브 바깥 테이프를 표현할 수 없어 이 방식 사용.
       같은 쪽 테이프에 너무 가까운 후보(커브 안쪽 모서리)는 제외하고 다시 줄 세움
    """
    half = lane_width_m / 2
    paths = []
    for points in lines:
        x, y = points[:, 0], points[:, 1]
        keep = np.isfinite(x) & np.isfinite(y) & (x > view_range[0]) & (x < view_range[1])
        if np.count_nonzero(keep) >= min_points:
            path = tape_path(points[keep])
            # 15 cm보다 짧은 조각은 방향을 알 수 없어 제외
            if np.hypot(*np.diff(path, axis=0).T).sum() >= 0.15:
                paths.append(path)

    sided = []                                    # (테이프 점, 왼쪽 1 / 오른쪽 -1), 차에 가까운 것부터
    for path in sorted(paths, key=lambda p: np.hypot(*p[0])):
        gap, sign = min(((np.hypot(*(path[0] - t[-1])), s) for t, s in sided), default=(np.inf, 0))
        if gap > half:
            # steady: 기준을 차 앞 ±0.15 m로 제한 (직전 중앙선이 한 번 튀어도 좌/우가 뒤집히지 않게)
            reference = center_y(previous, path[0, 0])
            offset = path[0, 1] - (np.clip(reference, -0.15, 0.15) if steady else reference)
            if abs(offset) > lane_width_m:
                continue
            sign = 1 if offset > 0 else -1
        sided.append((path, sign))

    candidates = []
    for path, sign in sided:
        i = np.arange(len(path))
        heading = path[np.minimum(i + 2, len(path) - 1)] - path[np.maximum(i - 2, 0)]
        heading /= np.maximum(np.hypot(heading[:, 0], heading[:, 1]), 1e-9)[:, None]
        center = path - sign * half * np.stack([-heading[:, 1], heading[:, 0]], axis=1)
        same_side = np.vstack([t for t, s in sided if s == sign])
        gap = center[:, None] - same_side[None]
        candidates.append(center[np.hypot(gap[..., 0], gap[..., 1]).min(axis=1) > 0.9 * half])
    center = np.vstack(candidates) if candidates else np.empty((0, 2))
    # 좌/우 후보를 합쳐 0.1 m 간격으로 다시 줄 세움
    return tape_path(center, step=0.1) if len(center) else None


def tape_length(lines, view_range) -> float:
    """보이는 테이프 중 가장 긴 조각의 길이 [m]."""
    longest = 0.0
    for points in lines:
        points = points[(points[:, 0] > view_range[0]) & (points[:, 0] < view_range[1])]
        if len(points) >= 8:
            longest = max(longest, float(np.hypot(*np.diff(np.percentile(points, [2, 98], axis=0), axis=0)[0])))
    return longest


def detect_center(bgr, homography, previous, p, model=None, start_m=0.0) -> np.ndarray:
    """영상 한 장 → 중앙선 점 (N, 2) (못 찾으면 None). p는 노드 파라미터 dict."""
    mask = model.mask(bgr) if model else yellow_mask(bgr, p['hsv_low'], p['hsv_high'])
    lines = ground_lines(mask, homography, p['mask_stride_px'], p['min_blob_area_px'])
    if start_m and tape_length(lines, (p['view_min_m'], p['view_max_m'])) < start_m:
        return None                 # 라이다 구간의 짧은 테이프 조각
    return fit_center(lines, previous, p['lane_width_m'], (p['view_min_m'], p['view_max_m']),
                      p['min_lane_points'], p.get('steady_center', True))


# =====================================================================
# 노드
# =====================================================================

PARAMS = {
    'hsv_low': [18, 50, 120],      # 기본값 = 수업(IRCV 3주차) 테이프. 시연장 값은 config/lane_detection.yaml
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
    'steady_center': True,         # 좌/우 구분 기준을 차 앞 ±0.15 m로 제한 (direction:=cw는 끔)
    'path_points': 20,
    'lost_reset_s': 0.5,
    'start_tape_m': 0.10,          # 차선을 새로 잡을 때 필요한 최소 테이프 길이 [m]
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
            self.center = STRAIGHT      # 오래 놓쳤으면 정면 기준으로 다시 구분
        center = detect_center(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), self.homography, self.center, self.p, self.model,
                               self.p['start_tape_m'] if start else 0.0)
        if center is None:
            return
        self.center, self.last_found_s = center, now_s
        # 중앙선을 따라 같은 간격으로 path_points개 (보인 범위만, 연장 없음)
        along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(center, axis=0).T))])
        at = np.linspace(0.0, along[-1], self.p['path_points'])
        path = Path()
        path.header.stamp = msg.header.stamp
        path.header.frame_id = 'base_link'
        for x, y in zip(np.interp(at, along, center[:, 0]), np.interp(at, along, center[:, 1])):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.pub_center.publish(path)


def declare_params(node: Node, defaults: dict) -> dict:
    """파라미터 선언 후 기본값 타입으로 변환한 dict 반환 (yaml에 2.0 대신 2를 써도 됨)."""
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
