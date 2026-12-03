#!/usr/bin/env python3
"""
제어: 인지가 낸 차선 중앙선을 Pure Pursuit로 따라간다.

입력   /perception/lane_center   nav_msgs/Path       차선 중앙선 (base_link 기준, stamp = 사진을 찍은 시각)
       /odom                     nav_msgs/Odometry   지연 보정용 차 움직임. launch가 연결한다
                                                     (시뮬 /ego_racecar/odom = 무게중심, 실차 /odom_corrected = 뒤축, vesc_odom_node)
출력   /control/lane_drive       ackermann_msgs/AckermannDriveStamped
                                 차선을 lost_timeout_s 안에 봤을 때만 낸다. 언제 이 명령을 쓸지는 판단 노드가 정한다.

지연 보정 (compensate_latency): 중앙선은 사진을 찍은 순간의 차 기준이다. 사진이 찍혀 중앙선이 오기까지
(2026-11-22 시뮬 측정 0.15~0.2 s) 차가 움직였으므로, odom으로 찍은 시각 → 지금 움직인 만큼 중앙선을 옮겨 쓴다.
옮기지 않으면 늘 한 박자 늦게 꺾어 약 2초 주기로 출렁인다. odom이 없거나 찍은 시각이 odom 기록 밖이면
옮기지 않고 그대로 쓴다.

속도 (lane_speed): 보이는 중앙선이 길고 곧으면 straight_speed_mps, 휘었거나 짧으면 speed_mps.
straight_speed_mps가 speed_mps 이하면(기본 0) 늘 speed_mps다. 실차는 launch 인자 lane_straight_speed로 켠다.

중앙선이 straight_after_s보다 오래 안 오면 핸들을 편다(조향 0, 속도 speed_mps). 테이프가 끝나는 카메라 구간
출구에서 마지막 중앙선(곡선 끝을 늘려 맞춘 모양)을 계속 따라가면 핸들을 크게 꺾기 때문이다. 시뮬 기록에서
중앙선이 0.12 s 넘게 끊긴 곳은 모두 구간 끝 0.6 m 안이었다 (2026-11-22).
"""

from collections import deque

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry, Path
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from f1_control.pure_pursuit import point_at_distance, steering, to_body

PARAMS = {
    'wheelbase_m': 0.3302,      # bringup/f1_bringup/config/vehicle.yaml에서 온다
    'cog_x_m': 0.17145,         # vehicle.yaml. odom_point가 cog일 때 뒤축까지 거리
    'lookahead_m': 0.90,
    'speed_mps': 1.7,
    'straight_speed_mps': 0.0,  # 보이는 중앙선이 길고 곧을 때 속도. speed_mps 이하면 끈다 (늘 speed_mps)
    'lost_timeout_s': 0.5,
    'straight_after_s': 0.2,
    'compensate_latency': True,
    'odom_point': 'rear_axle',  # odom 위치가 차의 어느 점인가: rear_axle | cog (launch가 넘긴다)
    'odom_history_s': 1.0,      # 이만큼의 odom을 기억한다 (지연보다 길게)
    'rate_hz': 30.0,
}


def lane_command(points: np.ndarray, lookahead_m: float, wheelbase_m: float) -> float:
    """중앙선 점들(뒤축 기준) → 조향각 [rad]."""
    return steering(*point_at_distance(points, lookahead_m), wheelbase_m)


# 직선/커브 판단 (2026-12-03 lap2 bag): 직선에서 중앙선이 돌아간 각도 0.10~0.33 rad, 보이는 길이 1.1~1.4 m.
# 커브와 출구는 0.46 rad 이상. 파이프 통로 입구에서는 중앙선이 0.3 m 안팎으로 짧아져 각도가 0으로 나온다.
STRAIGHT_TURN_RAD, CURVE_TURN_RAD, STRAIGHT_MIN_LENGTH_M = 0.30, 0.45, 0.8


def lane_speed(points: np.ndarray, curve_mps: float, straight_mps: float) -> float:
    """
    중앙선 점들(차에 가까운 것부터) → 속도. 첫 점에서 0.3 m 이상 떨어진 점들 쪽 방향이 정면에서 가장 많이 돌아간
    각도가 STRAIGHT_TURN_RAD 이하면 straight_mps, CURVE_TURN_RAD 이상이면 curve_mps, 그 사이는 선형.
    보이는 중앙선이 STRAIGHT_MIN_LENGTH_M보다 짧으면 휘었는지 알 수 없어 curve_mps.
    """
    reach = points - points[0]
    far = np.hypot(reach[:, 0], reach[:, 1]) >= 0.3
    if straight_mps <= curve_mps or np.hypot(*reach[-1]) < STRAIGHT_MIN_LENGTH_M or not far.any():
        return curve_mps
    turn = np.max(np.abs(np.arctan2(reach[far, 1], reach[far, 0])))
    ratio = np.clip((turn - STRAIGHT_TURN_RAD) / (CURVE_TURN_RAD - STRAIGHT_TURN_RAD), 0.0, 1.0)
    return float(straight_mps - (straight_mps - curve_mps) * ratio)


def lane_steering(points, age_s, lookahead_m, wheelbase_m, straight_after_s) -> float:
    """중앙선이 age_s 전 것이다. straight_after_s보다 오래됐으면 0 (핸들을 편다), 아니면 Pure Pursuit."""
    return 0.0 if age_s > straight_after_s else lane_command(points, lookahead_m, wheelbase_m)


def odom_to_rear_axle(x, y, yaw, back_m) -> tuple:
    """odom 점(앞으로 back_m만큼 떨어진 점)의 자세 → 뒤축(base_link) 자세."""
    return x - back_m * np.cos(yaw), y - back_m * np.sin(yaw), yaw


def pose_at(history, stamp_s):
    """(시각, x, y, yaw) 기록(오래된 것부터)에서 stamp_s 때 자세. 두 기록 사이는 선형 보간.
    stamp_s가 기록보다 이르면 None (알 수 없음), 늦으면 마지막 자세."""
    if not history or stamp_s < history[0][0]:
        return None
    if stamp_s >= history[-1][0]:
        return tuple(history[-1][1:])
    for k in range(len(history) - 1, 0, -1):
        t0, t1 = history[k - 1][0], history[k][0]
        if t0 <= stamp_s:
            a, b = history[k - 1], history[k]
            w = 0.0 if t1 <= t0 else (stamp_s - t0) / (t1 - t0)
            dyaw = np.arctan2(np.sin(b[3] - a[3]), np.cos(b[3] - a[3]))
            return a[1] + w * (b[1] - a[1]), a[2] + w * (b[2] - a[2]), a[3] + w * dyaw
    return None


def shift_path(points: np.ndarray, pose_then, pose_now) -> np.ndarray:
    """pose_then(사진 찍을 때 뒤축 자세) 기준 점들을 pose_now(지금) 기준으로. 그사이 차가 움직인 만큼 옮긴다."""
    x, y, yaw = pose_then
    c, s = np.cos(yaw), np.sin(yaw)
    world = np.stack([x + c * points[:, 0] - s * points[:, 1], y + s * points[:, 0] + c * points[:, 1]], axis=1)
    return to_body(world, *pose_now)


class LaneFollowNode(Node):

    def __init__(self):
        super().__init__('lane_follow')
        self.p = declare_params(self, PARAMS)
        offsets = {'rear_axle': 0.0, 'cog': self.p['cog_x_m']}
        if self.p['odom_point'] not in offsets:
            self.get_logger().fatal(f"odom_point는 {tuple(offsets)} 중 하나 (지금 {self.p['odom_point']!r})")
            raise SystemExit(1)
        self.odom_back_m = offsets[self.p['odom_point']]
        self.lane = None            # (중앙선 점 (N, 2), 받은 시각, 찍은 시각)
        self.odom = deque()         # (시각, 뒤축 x, y, yaw)
        self.missed = 0             # 찍은 시각이 odom 기록 밖이었던 횟수 (로그용)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, '/control/lane_drive', 10)
        self.create_subscription(Path, '/perception/lane_center', self.on_lane, 10)
        if self.p['compensate_latency']:
            self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_timer(1.0 / self.p['rate_hz'], self.run)

    def on_lane(self, msg):
        points = np.array([[q.pose.position.x, q.pose.position.y] for q in msg.poses])
        if len(points):
            self.lane = (points, self.now_s(), stamp_s(msg.header.stamp))

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        t = stamp_s(msg.header.stamp)
        self.odom.append((t, *odom_to_rear_axle(msg.pose.pose.position.x, msg.pose.pose.position.y, yaw,
                                                 self.odom_back_m)))
        while self.odom and self.odom[0][0] < t - self.p['odom_history_s']:
            self.odom.popleft()

    def run(self):
        if self.lane is None:
            return
        points, received_s, taken_s = self.lane
        age_s = self.now_s() - received_s
        if age_s > self.p['lost_timeout_s']:
            return
        if self.p['compensate_latency'] and self.odom:
            then = pose_at(self.odom, taken_s)
            if then is not None:
                points = shift_path(points, then, self.odom[-1][1:])
                self.missed = 0
            else:
                self.missed += 1
                if self.missed == int(self.p['rate_hz']):     # 1초 내내 못 맞추면 한 번 알린다
                    self.get_logger().warn('중앙선을 찍은 시각이 odom 기록 밖이다. 지연 보정 없이 따라간다 '
                                           '(odom이 안 오거나 두 시각의 기준 시계가 다르다)')
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.drive.steering_angle = lane_steering(points, age_s, self.p['lookahead_m'], self.p['wheelbase_m'],
                                                 self.p['straight_after_s'])
        # 오래된 중앙선(핸들을 펴는 중)으로는 직선인지 모른다: 커브 속도
        out.drive.speed = (lane_speed(points, self.p['speed_mps'], self.p['straight_speed_mps'])
                           if age_s <= self.p['straight_after_s'] else self.p['speed_mps'])
        self.pub_drive.publish(out)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9


def stamp_s(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def declare_params(node: Node, defaults: dict) -> dict:
    """파라미터를 dynamic typing으로 선언하고 기본값 타입으로 바꿔 dict로 돌려준다 (yaml에 2.0 대신 2를 써도 된다)."""
    return {name: type(default)(node.declare_parameter(
        name, default, ParameterDescriptor(dynamic_typing=True)).value) for name, default in defaults.items()}


def main(args=None):
    rclpy.init(args=args)
    node = LaneFollowNode()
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
