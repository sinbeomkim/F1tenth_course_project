#!/usr/bin/env python3
"""
인지 (창의·도전 전용, car-creative.launch.py): 카메라 차선 안의 LiDAR 점을 장애물로 보고 회피용 중앙선 발행.

LiDAR만으로는 점이 차선 안인지 모름 (벽, 차선 밖 상자도 같은 점). 카메라 차선(바닥 좌표)과 LiDAR 점을
같은 base_link 좌표에서 비교해 차선 안 점만 장애물로 판단.

입력   /scan                           sensor_msgs/LaserScan
       /perception/lane_center         nav_msgs/Path       차선 중앙선 (lane_detection_node, base_link)
       /flir_camera/image_raw          sensor_msgs/Image   확인 영상용 (구독자가 있을 때만)
출력   /perception/lane_center_avoid   nav_msgs/Path       회피 중앙선 = 중앙선을 옆으로 offset만큼 이동 (장애물 없으면 그대로)
       /perception/lane_obstacle_m     std_msgs/Float32    차선 안 장애물까지 LiDAR 앞 거리 [m] (옆이면 0, 없으면 inf) → 감속
       /perception/path_blocked_m      std_msgs/Float32    회피 경로(차가 지나갈 폭) 위 장애물까지 거리 (없으면 inf) → 정지
       /perception/obstacle_image      sensor_msgs/Image   영상 위에 LiDAR 점(빨강 = 차선 안, 초록 = 밖)과 회피 경로 경계(노랑) 투영

회피 (avoid_offset): 장애물 점이 중앙선에서 옆으로 [lo, hi]에 있으면 왼쪽 빈 폭 = 차선 절반 - hi,
오른쪽 = lo + 차선 절반. 넓은 쪽 빈 공간 한가운데로 중앙선 이동. 장애물을 지날 때까지 같은 쪽 유지
(보이는 중앙선 구간에서 사라진 뒤에도 avoid_hold_s 동안).
"""

import copy

import cv2
from cv_bridge import CvBridge
from nav_msgs.msg import Path
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Float32
import yaml

from f1_perception.lane_detection_node import center_y

# 카메라 광학 좌표(x 오른쪽, y 아래, z 앞) → 몸체 좌표(x 앞, y 왼쪽, z 위). tools/lidar_camera_calib.py와 같은 값
R_BODY_FROM_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)


# =====================================================================
# 계산 (ROS 없음, test/test_lane_obstacle.py에서 직접 호출)
# =====================================================================

def scan_points(ranges, angle_min, angle_increment, lidar_x, body_half_width=0.2) -> np.ndarray:
    """LaserScan → base_link 바닥 좌표 (N, 2). 무한대·0 거리와 LiDAR 뒤 차체 안(|y| < body_half_width) 점은 제외."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.05)
    x, y = lidar_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
    body = (x < lidar_x) & (np.abs(y) < body_half_width)
    return np.c_[x[~body], y[~body]]


def in_lane(points, center, half_width, lidar_x, max_x, beyond_end=0.15) -> np.ndarray:
    """
    보이는 중앙선 구간(시작 ~ 끝 + beyond_end, LiDAR 앞, max_x 이하) 안에서 중앙선과 옆 거리가 half_width 미만인 점 (bool).
    중앙선 끝 너머는 제외 (구간 출구에서 휘어 들어가는 덕트 벽 오인 방지).
    """
    x = points[:, 0]
    ahead = (x > max(lidar_x, center[:, 0].min())) & (x <= min(max_x, center[:, 0].max() + beyond_end))
    return ahead & (np.abs(points[:, 1] - center_y(center, points[:, 0])) < half_width)


def extend_path(center, extend_m, back=4) -> np.ndarray:
    """
    중앙선 끝에 마지막 방향(끝 점과 back개 앞 점)으로 extend_m 늘린 점 하나 추가 (앞으로 안 가면 그대로).
    커브에서 중앙선이 짧게 보여도 장애물을 일찍 찾기 위함. 회피 판정에만 사용.
    """
    if extend_m <= 0 or len(center) < 2:
        return center
    step = center[-1] - center[max(0, len(center) - 1 - back)]
    n = float(np.hypot(*step))
    if n < 1e-6 or step[0] <= 0:
        return center
    return np.vstack([center, center[-1] + step / n * extend_m])


def avoid_offset(d, lane_half, side=0, min_gap=0.40) -> tuple:
    """
    장애물 점의 옆 거리 d → (중앙선 이동 거리, 고른 쪽 +1 왼쪽 / -1 오른쪽). 이동 위치 = 그 쪽 빈 공간의 한가운데.
    side가 0이 아니면 그 쪽 유지. 단, 그 쪽 빈 폭이 min_gap보다 좁고 반대쪽이 넓으면 변경
    (멀리서는 장애물 일부만 보여 처음 고른 쪽이 막혀 있을 수 있음).
    """
    lo, hi = float(np.min(d)), float(np.max(d))
    free = {1: lane_half - hi, -1: lo + lane_half}
    if side == 0 or (free[side] < min_gap <= free[-side]):
        side = 1 if free[1] >= free[-1] else -1
    return ((hi + lane_half) / 2 if side > 0 else (lo - lane_half) / 2), side


def obstacle_m(points, inside, lidar_x, min_points=3) -> float:
    """점들 중 min_points번째로 가까운 점의 LiDAR 앞 거리 (점 하나짜리 잡음은 무시, 옆이면 0). 없으면 inf."""
    x = np.sort(points[inside, 0])
    return max(0.0, float(x[min_points - 1] - lidar_x)) if len(x) >= min_points else float('inf')


def camera_pose(v) -> tuple:
    """vehicle.yaml 카메라 extrinsic → cv2.projectPoints용 (rvec, tvec). base_link 바닥 기준."""
    r, p, y = np.radians([v['camera_roll_deg'], v['camera_pitch_deg'], v['camera_yaw_deg']])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    R_cw = (Rz @ Ry @ Rx @ R_BODY_FROM_OPT).T
    C = np.array([v['camera_x_m'], v['camera_y_m'], v['camera_z_m']])
    return cv2.Rodrigues(R_cw)[0], -R_cw @ C


def project(xyz, rvec, tvec, K, D) -> np.ndarray:
    """base_link 3D 점 (N, 3) → 픽셀 (N, 2). 카메라 뒤의 점은 nan."""
    if not len(xyz):
        return np.zeros((0, 2))
    R = cv2.Rodrigues(rvec)[0]
    behind = (xyz @ R.T + tvec.ravel())[:, 2] < 0.1
    uv = cv2.projectPoints(np.asarray(xyz, float), rvec, tvec, K, D)[0].reshape(-1, 2)
    uv[behind] = np.nan
    return uv


# =====================================================================
# 노드
# =====================================================================

PARAMS = {
    'lidar_x_m': 0.275, 'lidar_z_m': 0.174,
    'camera_x_m': 0.0, 'camera_y_m': 0.0, 'camera_z_m': 0.0,
    'camera_roll_deg': 0.0, 'camera_pitch_deg': 0.0, 'camera_yaw_deg': 0.0,
    'camera_info_path': '',
    'lane_width_m': 1.10,         # 두 테이프 중심 사이 [m], lane_detection.yaml과 같은 값
    'pass_half_width_m': 0.20,    # 회피 경로에서 차가 지나갈 반폭 [m] (차폭 절반 0.155 + 여유). 여기에 장애물이 있으면 정지
    'avoid_half_width_m': 0.45,   # 중앙선에서 이 거리 안의 점을 차선 안 장애물로 판단 [m] (테이프 0.55보다 좁게: 바로 밖 덕트 제외)
    'avoid_extend_m': 0.8,        # 회피 판정 때 중앙선 끝을 더 늘려 볼 거리 [m] (정지 판정은 안 늘림)
    'avoid_hold_s': 1.5,          # 장애물이 앞에서 사라진 뒤 회피 쪽 유지 시간 [s] (0.7 m/s로 약 1 m, 차가 옆을 다 지남)
    'max_x_m': 2.5,               # 이보다 먼 점은 제외 [m] (차선은 2 m까지 보임)
    'min_points': 3,
    'lane_timeout_s': 0.3,
}


class LaneObstacleNode(Node):

    def __init__(self):
        super().__init__('lane_obstacle')
        self.p = {k: type(d)(self.declare_parameter(k, d, ParameterDescriptor(dynamic_typing=True)).value)
                  for k, d in PARAMS.items()}
        with open(self.p['camera_info_path']) as f:
            info = yaml.safe_load(f)
        self.K = np.array(info['camera_matrix']['data'], float).reshape(3, 3)
        self.D = np.array(info['distortion_coefficients']['data'], float)
        self.rvec, self.tvec = camera_pose(self.p)
        self.lane = None                  # (중앙선 (N, 2), 받은 시각)
        self.points, self.inside = np.zeros((0, 2)), np.zeros(0, bool)
        self.offset, self.side = 0.0, 0   # 중앙선을 옮길 거리 [m] (왼쪽 +), 고른 쪽
        self.last_seen_s = None           # 앞 구간에서 차선 안 장애물을 마지막으로 본 시각
        self.switched = False             # 이번 장애물에서 고른 쪽을 이미 바꿨는지
        self.bridge = CvBridge()

        self.pub_path = self.create_publisher(Path, '/perception/lane_center_avoid', 10)
        self.pub_dist = self.create_publisher(Float32, '/perception/lane_obstacle_m', 10)
        self.pub_block = self.create_publisher(Float32, '/perception/path_blocked_m', 10)
        self.pub_img = self.create_publisher(Image, '/perception/obstacle_image', 1)
        self.create_subscription(Path, '/perception/lane_center', self.on_lane, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Image, '/flir_camera/image_raw', self.on_image, qos_profile_sensor_data)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_lane(self, msg):
        if not msg.poses:
            return
        self.lane = (np.array([[q.pose.position.x, q.pose.position.y] for q in msg.poses]), self.now_s())
        out = copy.deepcopy(msg)          # 시각 유지 (lane_follow 지연 보정에 사용)
        for q in out.poses:
            q.pose.position.y += self.offset
        self.pub_path.publish(out)

    def on_scan(self, msg):
        p = self.p
        self.points = scan_points(msg.ranges, msg.angle_min, msg.angle_increment, p['lidar_x_m'])
        if self.lane is None or self.now_s() - self.lane[1] > p['lane_timeout_s']:
            self.inside = np.zeros(len(self.points), bool)
            self.offset, self.side, self.switched = 0.0, 0, False
            return
        center, now_s = self.lane[0], self.now_s()
        ahead = extend_path(center, p['avoid_extend_m'])          # 회피 판정만 더 멀리
        self.inside = in_lane(self.points, ahead, p['avoid_half_width_m'], p['lidar_x_m'], p['max_x_m'])
        if np.count_nonzero(self.inside) >= p['min_points']:
            d = self.points[self.inside, 1] - center_y(ahead, self.points[self.inside, 0])
            # 장애물 하나에 방향 변경은 한 번만 (중앙선이 흔들려 좌우로 뒤집히는 것 방지)
            min_gap = 0.0 if self.switched else 2 * p['pass_half_width_m']
            offset, side = avoid_offset(d, p['lane_width_m'] / 2, self.side, min_gap)
            if side != self.side:
                self.switched = self.side != 0
                self.get_logger().info(f"차선 안 장애물: {'왼쪽' if side > 0 else '오른쪽'}으로 {abs(offset):.2f} m 비켜 간다")
            self.offset, self.side, self.last_seen_s = offset, side, now_s
            lane_m = obstacle_m(self.points, self.inside, p['lidar_x_m'], p['min_points'])
        elif self.side and now_s - self.last_seen_s < p['avoid_hold_s']:
            lane_m = 0.0                  # 차 옆을 지나는 중: 회피 쪽과 감속 유지
        else:
            self.offset, self.side, self.switched, lane_m = 0.0, 0, False, float('inf')
        blocked = in_lane(self.points, center + [0.0, self.offset], p['pass_half_width_m'], p['lidar_x_m'], p['max_x_m'])
        self.pub_dist.publish(Float32(data=lane_m))
        self.pub_block.publish(Float32(data=obstacle_m(self.points, blocked, p['lidar_x_m'], p['min_points'])))

    def on_image(self, msg):
        if self.pub_img.get_subscription_count() == 0:     # 구독자가 없으면 생략 (Jetson CPU 절약)
            return
        img = cv2.resize(self.bridge.imgmsg_to_cv2(msg, 'bgr8'), None, fx=0.5, fy=0.5)
        K = self.K * [[0.5], [0.5], [1.0]]
        pts, inside = self.points, self.inside
        uv = project(np.c_[pts, np.full(len(pts), self.p['lidar_z_m'])], self.rvec, self.tvec, K, self.D)
        for (u, v), hit in zip(uv, inside):
            if np.isfinite(u) and 0 <= u < img.shape[1] and 0 <= v < img.shape[0]:
                cv2.circle(img, (int(u), int(v)), 4 if hit else 2, (0, 0, 255) if hit else (0, 200, 0), -1)
        if self.lane is not None and self.now_s() - self.lane[1] <= self.p['lane_timeout_s']:
            c, half = self.lane[0] + [0.0, self.offset], self.p['pass_half_width_m']
            for side in (half, -half):
                edge = project(np.c_[c[:, 0], c[:, 1] + side, np.zeros(len(c))], self.rvec, self.tvec, K, self.D)
                edge = edge[np.isfinite(edge[:, 0])]
                cv2.polylines(img, [edge.astype(np.int32)], False, (0, 255, 255), 2)
        if self.side:
            cv2.putText(img, f"AVOID {'LEFT' if self.side > 0 else 'RIGHT'} {abs(self.offset):.2f} m", (20, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 0, 255), 3)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = msg.header
        self.pub_img.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LaneObstacleNode()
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
