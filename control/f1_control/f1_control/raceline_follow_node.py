#!/usr/bin/env python3
"""
제어: 미리 계산한 레이스라인을 Pure Pursuit로 따라간다.

입력   /pf/pose/odom              nav_msgs/Odometry        맵 좌표의 차 위치 (실차 particle filter, LiDAR 위치)
                                                           시뮬은 launch가 /ego_racecar/odom (무게중심)으로 바꿔 연결한다
       /scan                      sensor_msgs/LaserScan    경로 앞 장애물 확인
출력   /control/raceline_drive    ackermann_msgs/AckermannDriveStamped   쓸 수 있을 때만 낸다
       /control/raceline_status   std_msgs/String          active / blocked / off_line / pose_stale / no_pose / no_scan
       /control/raceline_path     nav_msgs/Path            레이스라인 (RViz용, 시작할 때 한 번)

명령을 내지 않는 경우 (판단 노드가 gap follow로 넘긴다)
    no_pose / pose_stale  위치추정이 없거나 pose_timeout_s보다 오래됨
    off_line              레이스라인에서 max_offset_m보다 멀다 (위치추정이 틀렸을 수 있다)
    blocked               경로 앞쪽 띠(차폭/2 + obstacle_margin_m) 안에 LiDAR 점이 있다. 미리 계산한
                          레이스라인은 시연 때 놓인 박스를 모른다. 비켜 가는 일은 gap follow가 하고,
                          띠가 비고 yield_hold_s가 지나면 다시 잡는다.

레이스라인 CSV는 TUMFTM global_racetrajectory_optimization 출력 형식이다 (docs/raceline.md).
"""

from dataclasses import dataclass
import math

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from f1_control.pure_pursuit import steering, to_body


# =====================================================================
# 계산 (ROS 없음, test/test_raceline_follow.py가 직접 부른다)
# =====================================================================

def load_raceline_csv(path: str) -> tuple:
    """
    TUMFTM 출력(traj_race_cl.csv)을 읽어 (xy (N, 2), speed (N,)).
    열: s_m; x_m; y_m; psi_rad; kappa_radpm; vx_mps; ax_mps2. '#' 줄은 머리말이다.
    psi는 이 도구의 방향 기준(0 = 북쪽)이라 쓰지 않는다. x, y, vx만 쓴다.
    """
    with open(path) as f:
        rows = [line for line in f if line.strip() and not line.lstrip().startswith('#')]
    delimiter = ';' if ';' in rows[0] else ','
    data = np.array([[float(v) for v in row.split(delimiter)] for row in rows])
    if data.ndim != 2 or data.shape[1] < 7:
        raise ValueError(f'{path}: 열이 7개(s, x, y, psi, kappa, vx, ax)여야 한다 (지금 {data.shape})')
    xy, speed = data[:, 1:3], data[:, 5]
    if np.hypot(*(xy[-1] - xy[0])) < 1e-6:
        xy, speed = xy[:-1], speed[:-1]          # 닫힌 루프의 반복된 끝점
    return xy, speed


def resample_loop(xy: np.ndarray, speed: np.ndarray, step_m: float) -> tuple:
    """닫힌 루프를 step_m 간격으로 다시 찍는다. 원본 간격이 커도 가까운 점을 정확히 찾게 한다."""
    closed = np.vstack([xy, xy[:1]])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(closed, axis=0).T))])
    t = np.arange(0.0, s[-1], step_m)
    new_xy = np.stack([np.interp(t, s, closed[:, 0]), np.interp(t, s, closed[:, 1])], axis=1)
    return new_xy, np.interp(t, s, np.append(speed, speed[0]))


def path_blocked(scan_body: np.ndarray, path_body: np.ndarray, half_width_m: float, min_points: int) -> bool:
    """경로 점들에서 half_width_m 안에 LiDAR 점이 min_points개 이상이면 막힌 것으로 본다."""
    lo, hi = path_body.min(axis=0) - half_width_m, path_body.max(axis=0) + half_width_m
    near = scan_body[np.all((scan_body >= lo) & (scan_body <= hi), axis=1)]
    if len(near) < min_points:
        return False
    d = np.min(np.linalg.norm(near[:, None, :] - path_body[None, :, :], axis=2), axis=1)
    return int(np.count_nonzero(d < half_width_m)) >= min_points


@dataclass
class Command:
    publish: bool
    steering_rad: float = 0.0
    speed_mps: float = 0.0
    status: str = ''


class RacelineFollower:
    """레이스라인 위 위치를 기억하며 한 스텝씩 조향·속도를 낸다. p는 노드 파라미터 dict."""

    def __init__(self, xy: np.ndarray, speed: np.ndarray, p: dict):
        self.p = p
        self.xy, self.speed = resample_loop(xy, speed, p['resample_step_m'])
        self.n = len(self.xy)
        self.hint = None                         # 직전 가장 가까운 인덱스
        self.blocked_until_s = -math.inf
        self.speed_cmd = p['min_speed_mps']

    def nearest(self, x, y) -> int:
        """
        가장 가까운 경로 점. 직전 위치가 있으면 그 앞뒤 search_window_m 안에서만 찾는다.
        전체에서 찾으면 트랙이 가까이 겹치는 곳(헤어핀 양쪽)에서 반대편으로 튈 수 있다.
        """
        if self.hint is None:
            idx = np.arange(self.n)
        else:
            reach = int(self.p['search_window_m'] / self.p['resample_step_m'])
            idx = np.arange(self.hint - reach, self.hint + reach + 1) % self.n
        return int(idx[np.argmin(np.hypot(self.xy[idx, 0] - x, self.xy[idx, 1] - y))])

    def ahead(self, start: int, distance_m: float) -> np.ndarray:
        """start부터 경로를 따라 distance_m만큼의 인덱스."""
        return np.arange(start, start + max(2, int(distance_m / self.p['resample_step_m']))) % self.n

    def step(self, now_s: float, pose, pose_age_s: float, scan_body: np.ndarray) -> Command:
        """pose = 뒤축의 (x, y, yaw) 맵 좌표 또는 None. scan_body = 뒤축 기준 LiDAR 점 (K, 2)."""
        p = self.p
        if pose is None:
            return Command(False, status='no_pose')
        if pose_age_s > p['pose_timeout_s']:
            self.hint = None
            return Command(False, status='pose_stale')
        x, y, yaw = pose
        i = self.nearest(x, y)
        if math.hypot(self.xy[i, 0] - x, self.xy[i, 1] - y) > p['max_offset_m']:
            self.hint = None                     # 다음에는 전체에서 다시 찾는다
            return Command(False, status='off_line')
        self.hint = i

        # 목표점: 경로를 따라가며 뒤축에서 lookahead 이상 떨어진 첫 점
        lookahead_m = float(np.clip(p['lookahead_time_s'] * self.speed_cmd, p['min_lookahead_m'], p['max_lookahead_m']))
        idx = self.ahead(i, 2.0 * lookahead_m)
        far = np.hypot(self.xy[idx, 0] - x, self.xy[idx, 1] - y) >= lookahead_m
        j = int(idx[np.argmax(far)]) if far.any() else int(idx[-1])
        tx, ty = to_body(self.xy[j:j + 1], x, y, yaw)[0]
        steer = steering(tx, ty, p['wheelbase_m'])
        # 목표점 쪽이 더 느리면 미리 줄인다 (코너 진입 전 감속)
        speed = float(np.clip(min(self.speed[i], self.speed[j]) * p['speed_scale'],
                              p['min_speed_mps'], p['max_speed_mps']))

        check_m = float(np.clip(p['check_time_s'] * speed, p['min_check_m'], p['max_check_m']))
        path_body = to_body(self.xy[self.ahead(i, check_m)], x, y, yaw)
        half_width_m = p['car_width_m'] / 2.0 + p['obstacle_margin_m']
        if path_blocked(scan_body, path_body, half_width_m, p['min_obstacle_points']):
            self.blocked_until_s = now_s + p['yield_hold_s']
        if now_s < self.blocked_until_s:
            return Command(False, status='blocked')
        self.speed_cmd = speed
        return Command(True, steer, speed, 'active')


# =====================================================================
# 노드
# =====================================================================

PARAMS = {
    'raceline_csv': '',
    'pose_point': 'lidar',          # pose 토픽이 차의 어느 점 위치인가: lidar | cog | rear_axle
    'wheelbase_m': 0.3302,          # 차량 상수 4개는 bringup/f1_bringup/config/vehicle.yaml에서 온다
    'car_width_m': 0.31,
    'lidar_x_m': 0.275,
    'cog_x_m': 0.17145,
    'speed_scale': 0.6,
    'min_speed_mps': 1.7,
    'max_speed_mps': 4.0,
    'lookahead_time_s': 0.35,
    'min_lookahead_m': 0.8,
    'max_lookahead_m': 2.0,
    'resample_step_m': 0.05,
    'search_window_m': 3.0,
    'pose_timeout_s': 0.3,
    'max_offset_m': 0.5,
    'obstacle_margin_m': 0.10,
    'check_time_s': 1.0,
    'min_check_m': 1.0,
    'max_check_m': 3.0,
    'min_obstacle_points': 3,
    'yield_hold_s': 1.0,
    'scan_max_range_m': 10.0,
    'rate_hz': 40.0,
}


class RacelineFollowNode(Node):

    def __init__(self):
        super().__init__('raceline_follow')
        self.p = declare_params(self, PARAMS)
        offsets = {'lidar': self.p['lidar_x_m'], 'cog': self.p['cog_x_m'], 'rear_axle': 0.0}
        if self.p['pose_point'] not in offsets:
            self.get_logger().fatal(f"pose_point는 {tuple(offsets)} 중 하나 (지금 {self.p['pose_point']!r})")
            raise SystemExit(1)
        self.pose_back_m = offsets[self.p['pose_point']]     # pose 점 → 뒤축 거리
        try:
            xy, speed = load_raceline_csv(self.p['raceline_csv'])
        except (OSError, ValueError, IndexError) as error:
            self.get_logger().fatal(f"레이스라인을 못 읽음 ({self.p['raceline_csv']!r}): {error}")
            raise SystemExit(1) from error
        self.follower = RacelineFollower(xy, speed, self.p)
        self.pose, self.scan, self.status = None, None, ''

        self.pub_drive = self.create_publisher(AckermannDriveStamped, '/control/raceline_drive', 10)
        self.pub_status = self.create_publisher(String, '/control/raceline_status', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_path = self.create_publisher(Path, '/control/raceline_path', latched)
        self.create_subscription(Odometry, '/pf/pose/odom', lambda msg: setattr(self, 'pose', (msg, self.now_s())), 10)
        self.create_subscription(LaserScan, '/scan', lambda msg: setattr(self, 'scan', msg), qos_profile_sensor_data)
        self.create_timer(1.0 / self.p['rate_hz'], self.run)

        self.publish_path()
        self.get_logger().info(f'레이스라인 {self.follower.n}점, pose 기준점 = {self.p["pose_point"]}')

    def run(self):
        now_s = self.now_s()
        if self.scan is None:
            command = Command(False, status='no_scan')     # 스캔 없이는 장애물을 모르니 달리지 않는다
        else:
            pose, age_s = None, math.inf
            if self.pose is not None:
                msg, received_s = self.pose
                q, pos = msg.pose.pose.orientation, msg.pose.pose.position
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                back = self.pose_back_m
                pose = (pos.x - back * math.cos(yaw), pos.y - back * math.sin(yaw), yaw)
                age_s = now_s - received_s
            command = self.follower.step(now_s, pose, age_s, self.scan_points())

        if command.publish:
            out = AckermannDriveStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'base_link'
            out.drive.steering_angle, out.drive.speed = command.steering_rad, command.speed_mps
            self.pub_drive.publish(out)
        if command.status != self.status:
            self.get_logger().info(f'상태: {command.status}')
            self.status = command.status
        self.pub_status.publish(String(data=command.status))

    def scan_points(self) -> np.ndarray:
        """LaserScan → 뒤축 기준 점 (K, 2). LiDAR가 차 축과 같은 방향으로 달렸다고 본다 (F1TENTH TF yaw 0)."""
        s = self.scan
        r = np.asarray(s.ranges, dtype=float)
        a = s.angle_min + s.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > s.range_min) & (r < self.p['scan_max_range_m'])
        return np.stack([r[ok] * np.cos(a[ok]) + self.p['lidar_x_m'], r[ok] * np.sin(a[ok])], axis=1)

    def publish_path(self):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'map'
        for x, y in self.follower.xy[::4]:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        self.pub_path.publish(path)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9


def declare_params(node: Node, defaults: dict) -> dict:
    """파라미터를 dynamic typing으로 선언하고 기본값 타입으로 바꿔 dict로 돌려준다 (yaml에 2.0 대신 2를 써도 된다)."""
    return {name: type(default)(node.declare_parameter(
        name, default, ParameterDescriptor(dynamic_typing=True)).value) for name, default in defaults.items()}


def main(args=None):
    rclpy.init(args=args)
    node = RacelineFollowNode()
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
