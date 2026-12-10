#!/usr/bin/env python3
"""
인지 (creative 전용): 카메라가 찾은 차선 안에 LiDAR 점이 있으면 장애물로 보고, 차선 안에서 비켜 갈 중앙선을 낸다.
car-creative.launch.py만 띄운다.

입력   /scan                           sensor_msgs/LaserScan
       /perception/lane_center         nav_msgs/Path       차선 중앙선 (lane_detection_node, base_link)
       /flir_camera/image_raw          sensor_msgs/Image   확인 영상용 (누가 볼 때만 쓴다)
출력   /perception/lane_center_avoid   nav_msgs/Path       비켜 갈 중앙선 = 차선 중앙선을 옆으로 offset만큼 옮긴 것
                                                           (장애물이 없으면 그대로). creative에서 lane_follow가 이걸 따라간다
       /perception/lane_obstacle_m     std_msgs/Float32    차선 안 장애물까지 LiDAR 앞 거리 [m] (지나가는 중이면 0), 없으면 inf.
                                                           drive_selector가 이 안이면 감속
       /perception/path_blocked_m      std_msgs/Float32    비켜 갈 경로(차 지나갈 폭) 위 장애물까지 거리, 없으면 inf.
                                                           drive_selector가 이 안이면 정지 (비켜도 못 지나갈 때)
       /perception/obstacle_image      sensor_msgs/Image   카메라 영상(절반 크기) 위에 LiDAR 점(빨강 = 차선 안 장애물,
                                                           초록 = 그 밖)과 비켜 갈 경로의 양쪽 경계(노랑)를 투영해 그린 것

비켜 가기 (avoid_offset): 차선 안 장애물 점들이 중앙선에서 옆으로 [lo, hi]에 있으면 왼쪽 빈 폭 = 차선 절반 - hi,
오른쪽 = lo + 차선 절반. 넓은 쪽 빈 공간 한가운데로 중앙선을 옮긴다. 장애물이 차 뒤로 빠질 때까지 고른 쪽을
바꾸지 않는다 (좌우로 흔들리지 않게). 장애물은 보이는 중앙선 구간(앞)에서만 찾고, 그 구간을 지나 차 옆으로
빠진 뒤에도 avoid_hold_s 동안 고른 쪽을 유지한다 (차 옆까지 보면 카메라 구간 입구·출구 덕트를 차선 안으로 봤다,
2026-12-10 bag: 정상 랩 카메라 구간의 30~60%에서 걸림).

라이다만으로는 '내 차선 안'인지 모른다 (벽·차선 밖 상자도 똑같이 점이다). 카메라 차선(바닥 좌표)과 LiDAR 점을
같은 base_link 좌표에서 맞대 차선 안 점만 장애물로 친다. 투영은 vehicle.yaml의 카메라 extrinsic(상자 보정)과
camera_info.yaml 내부값을 쓴다.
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
from f1_perception.lidar_camera_calib import R_BODY_FROM_OPT


# =====================================================================
# 계산 (ROS 없음, test/test_lane_obstacle.py가 직접 부른다)
# =====================================================================

def scan_points(ranges, angle_min, angle_increment, lidar_x, body_half_width=0.2) -> np.ndarray:
    """LaserScan → base_link 바닥 좌표 (N, 2). 무한대·0 거리와 LiDAR 뒤 차체 안(|y| < body_half_width) 점은 뺀다."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r > 0.05)
    x, y = lidar_x + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
    body = (x < lidar_x) & (np.abs(y) < body_half_width)
    return np.c_[x[~body], y[~body]]


def in_lane(points, center, half_width, lidar_x, max_x, beyond_end=0.15) -> np.ndarray:
    """
    보이는 중앙선 구간 (시작 ~ 끝 + beyond_end, LiDAR 앞, max_x 이하) 이면서 중앙선에서 옆으로 half_width 안인 점 (bool).
    half_width는 차선 폭이 아니라 차가 지나갈 폭이다 (차선 폭이면 옆 덕트 벽이 걸린다).
    중앙선 끝 너머는 보지 않는다: 늘려 보면 카메라 구간 출구에서 휘어 들어가는 덕트 벽을 장애물로 봤다
    (2026-12-10 175344 bag 61~62 s). 상자가 차선 위에 있으면 테이프가 상자 앞까지는 보여 중앙선이 거기까지 온다.
    """
    x = points[:, 0]
    ahead = (x > max(lidar_x, center[:, 0].min())) & (x <= min(max_x, center[:, 0].max() + beyond_end))
    return ahead & (np.abs(points[:, 1] - center_y(center, points[:, 0])) < half_width)


def extend_path(center, extend_m, back=4) -> np.ndarray:
    """
    중앙선 끝에 마지막 방향(끝 점과 back개 앞 점)으로 extend_m 늘린 점 하나를 붙인다. 앞으로 안 가면(dx <= 0) 그대로.
    커브에서는 중앙선이 1 m 남짓만 보여 장애물을 0.6~0.9 m에서야 찾았다 (2026-12-10 203350 bag). 비켜 가기 판정에만 쓴다.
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
    차선 안 장애물 점의 옆 거리 d로 (중앙선을 옮길 거리, 고른 쪽 +1 왼쪽 / -1 오른쪽).
    side가 0이 아니면 그 쪽을 유지한다. 다만 그 쪽 빈 폭이 min_gap(차가 지나갈 폭)보다 좁아졌고 반대쪽은 넓으면
    바꾼다: 처음엔 장애물 일부만 보여 고른 쪽이 가까이 가 보니 막혀 있었다 (2026-12-10 202507 bag 24 s, 빈 폭 0.1 m로 붙어 지나감).
    옮긴 곳 = 그 쪽 빈 공간(장애물 끝 ~ 테이프)의 한가운데.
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
    """vehicle.yaml 값 → cv2.projectPoints용 (rvec, tvec). base_link 바닥 기준, lidar_camera_calib.pose_from_pnp의 역."""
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
    'lane_width_m': 1.10,         # lane_detection.yaml과 같은 값 (두 테이프 중심 사이)
    'pass_half_width_m': 0.20,    # 비켜 갈 경로에서 이만큼 옆까지가 차가 지나갈 곳 (차폭 0.31 / 2 + 여유 0.05).
                                  # 여기에 장애물이 있으면 못 지나간다 (정지). 빈 폭이 0.40 m 이상이어야 지나간다
    'avoid_half_width_m': 0.45,   # 중앙선에서 이만큼 옆까지의 점을 차선 안 장애물로 본다. 0.55(테이프)면 테이프 바로 밖 덕트도 걸렸다
    'avoid_extend_m': 0.8,        # 비켜 가기 판정은 보이는 중앙선 끝에서 마지막 방향으로 이만큼 더 본다 (정지 판정은 안 늘린다)
    'avoid_hold_s': 1.5,         # 장애물이 앞 구간에서 사라진 뒤 이만큼 비켜 간 쪽을 유지 (0.7 m/s로 약 1 m: 차가 옆을 다 지나간다)
    'max_x_m': 2.5,               # 이보다 먼 점은 안 본다 (차선은 2 m까지 보인다)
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
        self.switched = False             # 이번 장애물에서 고른 쪽을 이미 한 번 바꿨는지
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
        out = copy.deepcopy(msg)          # 시각 도장은 그대로 둔다 (lane_follow 지연 보정이 쓴다)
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
        ahead = extend_path(center, p['avoid_extend_m'])          # 비켜 가기 판정만 더 멀리 본다
        self.inside = in_lane(self.points, ahead, p['avoid_half_width_m'], p['lidar_x_m'], p['max_x_m'])
        if np.count_nonzero(self.inside) >= p['min_points']:
            d = self.points[self.inside, 1] - center_y(ahead, self.points[self.inside, 0])
            # 장애물 하나에 한 번만 바꾼다: 테이프 갈림길에서 중앙선이 흔들려 좌우로 두 번 뒤집혔다 (202507 bag 24~25 s 재생)
            min_gap = 0.0 if self.switched else 2 * p['pass_half_width_m']
            offset, side = avoid_offset(d, p['lane_width_m'] / 2, self.side, min_gap)
            if side != self.side:
                self.switched = self.side != 0
                self.get_logger().info(f"차선 안 장애물: {'왼쪽' if side > 0 else '오른쪽'}으로 {abs(offset):.2f} m 비켜 간다")
            self.offset, self.side, self.last_seen_s = offset, side, now_s
            lane_m = obstacle_m(self.points, self.inside, p['lidar_x_m'], p['min_points'])
        elif self.side and now_s - self.last_seen_s < p['avoid_hold_s']:
            lane_m = 0.0                  # 차 옆을 지나는 중: 비켜 간 쪽과 감속 유지
        else:
            self.offset, self.side, self.switched, lane_m = 0.0, 0, False, float('inf')
        blocked = in_lane(self.points, center + [0.0, self.offset], p['pass_half_width_m'], p['lidar_x_m'], p['max_x_m'])
        self.pub_dist.publish(Float32(data=lane_m))
        self.pub_block.publish(Float32(data=obstacle_m(self.points, blocked, p['lidar_x_m'], p['min_points'])))

    def on_image(self, msg):
        if self.pub_img.get_subscription_count() == 0:     # 아무도 안 보면 그리지 않는다 (Jetson CPU)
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
