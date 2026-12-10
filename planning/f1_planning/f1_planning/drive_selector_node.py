#!/usr/bin/env python3
"""
판단: 제어 노드 둘의 명령 중 지금 쓸 것 하나를 골라 /drive로 보낸다.

입력   /scan                      sensor_msgs/LaserScan        카메라 구간 판단 (양옆 벽)
       /perception/lane_center    nav_msgs/Path                차선이 보이는지
       /control/gap_drive         ackermann_msgs/AckermannDriveStamped   gap follow
       /control/lane_drive        〃                           차선 추종 (차선이 보일 때만 낸다)
출력   /drive                     〃                           차(실차 mux의 navigation 입력, 시뮬 bridge)
       /planning/drive_mode       std_msgs/String              gap / lane / stop

고르는 규칙 (select)
    라이다 구간  : gap follow → 없으면 정지
    카메라 구간  : 차선 추종 → 없으면 정지. 벽이 없는 곳에서 gap follow는 넓은 빈 공간으로
                   차를 끌고 가기 때문에 카메라 구간에서는 쓰지 않는다.
    카메라 구간 판단 (section_step): 테이프가 lane_enter_s 동안 계속 보이고 옆 벽이 enter_open_sides쪽
                   이상 비면 들어간다 (0 = 벽은 안 본다). 테이프가 안 보이고 양옆 다 벽인 상태가
                   switch_hold_s 이어지면 나온다. 들어간 지 exit_walls_after_s가 지나면 테이프가 보여도
                   양옆 벽만으로 나온다: 출구 테이프가 파이프 입구까지 이어져 차가 벽 사이에 들어가서도
                   차선 추종이 계속 몰다 벽에 박았다 (2026-12-06 bag, 넘겨받을 때 앞 0.33~0.44 m).
                   enter_open_sides 1 = 한쪽 벽만 끝나도 넘겨받는다 (2026-12-03~). 2 = 양쪽 다 끝나야
                   (그 전 규칙). 2면 한쪽 벽이 먼저 끝나는 동안 gap follow가 빈 쪽으로 차를 돌려
                   차선 밖으로 샜다 (실차). 나오는 규칙(양쪽 다 벽)은 그대로라 들어가고 나오는 기준이 달라
                   깜빡이지 않는다.
    속도 상한 (speed_cap_active): 카메라 구간 바로 앞(라이다 구간인데 노란 테이프가 보임)과
                   카메라 구간에 들어간 뒤 entry_settle_s 동안 속도를 lane_ahead_speed_mps 이하로 자른다.
                   빠르게 들어가면 넘겨받기 전에 gap follow가 차를 돌리고, 넘겨받은 직후 차선 추종이
                   자리 잡기 전에 차선을 벗어난다 (실차). lane_ahead_speed_mps가 0이면 끈다.
"""

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Path
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String

SOURCES = ('gap', 'lane')


# =====================================================================
# 계산 (ROS 없음, test/test_drive_selector.py가 직접 부른다)
# =====================================================================

def walls_beside(ranges, angle_min, angle_increment, near_m, far_m, along_m, min_points=3) -> tuple:
    """
    LiDAR 옆쪽 띠 안에 벽 점이 있는지 (왼쪽, 오른쪽).
    띠 = 앞뒤 |x| < along_m, 옆 near_m < |y| < far_m. near_m보다 안쪽은 자기 차체 반사일 수 있어 뺀다.
    """
    r = np.nan_to_num(np.asarray(ranges, dtype=float), nan=0.0, posinf=0.0, neginf=0.0)
    a = angle_min + angle_increment * np.arange(len(r))
    x, y = r * np.cos(a), r * np.sin(a)
    band = (np.abs(x) < along_m) & (np.abs(y) > near_m) & (np.abs(y) < far_m)
    return (bool(np.count_nonzero(band & (y > 0)) >= min_points),
            bool(np.count_nonzero(band & (y < 0)) >= min_points))


def section_step(camera, since_s, left, right, lane_seen, now_s, hold_s, enter_open_sides=2,
                 exit_on_walls=False) -> tuple:
    """
    카메라 구간 상태 한 스텝. (camera, since_s)를 돌려준다.
    since_s는 '바꾸고 싶은 상태'가 시작된 시각이다. 차선 조건이 있어야 라이다 구간의 넓은
    코너를 카메라 구간으로 착각하지 않는다. enter_open_sides = 들어갈 때 비어야 하는 옆 수 (1 또는 2).
    exit_on_walls = 테이프가 보여도 양옆 벽만으로 나온다 (들어간 뒤 충분히 지났을 때 노드가 켠다).
    """
    open_sides = int(not left) + int(not right)
    want = (left and right and (exit_on_walls or not lane_seen)) if camera else (lane_seen and open_sides >= enter_open_sides)
    if not want:
        return camera, None
    since_s = now_s if since_s is None else since_s
    if now_s - since_s >= hold_s:
        return not camera, None
    return camera, since_s


def select(*, camera_section, gap_fresh, lane_ok, lane_blocked=False) -> str:
    """
    쓸 명령 'gap' | 'lane' | 'stop'.
    gap_fresh = 최근 gap follow 명령이 있음. lane_ok = 차선이 보이고 차선 추종 명령도 있음.
    lane_blocked = 카메라 차선 안 장애물이 obstacle_stop_m보다 가깝다 (creative 전용, 기본 꺼짐).
    """
    if camera_section:
        return 'lane' if lane_ok and not lane_blocked else 'stop'
    return 'gap' if gap_fresh else 'stop'


# =====================================================================
# 노드
# =====================================================================

def speed_cap_active(camera_section, lane_seen, in_section_s, settle_s, cap) -> bool:
    """
    속도 상한을 걸지. 라이다 구간: 차선이 보이면 (카메라 구간 바로 앞).
    카메라 구간: 들어간 지 settle_s가 안 됐으면 (차선 추종이 자리 잡는 동안). cap이 0 이하면 끔.
    """
    if cap <= 0:
        return False
    return in_section_s < settle_s if camera_section else lane_seen


def speed_limit(speed, active, cap) -> float:
    """active면 속도를 cap 이하로. 상한보다 느리거나 후진이면 그대로."""
    return min(speed, cap) if active else speed


PARAMS = {
    'lane_ahead_speed_mps': 1.5,
    'entry_settle_s': 1.0,
    'enter_open_sides': 1,
    'lane_timeout_s': 0.5,
    'cmd_timeout_s': 0.2,
    'wall_near_m': 0.20,
    'wall_far_m': 1.30,
    'wall_along_m': 0.50,
    'wall_min_points': 3,
    'switch_hold_s': 0.2,
    'exit_walls_after_s': 2.0,
    'lane_gap_s': 0.15,
    'lane_slow_s': 0.3,
    'lane_enter_s': 0.7,
    # creative (lane_obstacle_node): obstacle_stop_m가 0이면 아래 셋 다 끔 (랩 주행)
    'obstacle_stop_m': 0.0,       # 카메라 구간에서 비켜 갈 경로 위 장애물(path_blocked_m)이 LiDAR 앞 이만큼 안이면 정지
    'obstacle_slow_m': 2.0,       # 카메라 구간에서 차선 안 장애물(lane_obstacle_m, 옆이면 0)이 이만큼 안이면 감속
    'obstacle_slow_mps': 0.7,     # 비켜 가는 동안 속도. lane_follow.yaml: 실차 모터가 너무 느리면 덜컹거린다
    'obstacle_timeout_s': 0.3,
    'camera_only': False,         # creative: 늘 카메라 구간 (차선 추종만, 차선을 놓치면 정지). 랩 주행은 끔
    'obstacle_hold_s': 0.3,      # 장애물이 이만큼 계속 보여야 선다. 2026-12-10 bag 16개: 주행 중 오인은 덕트 출구에서 0.25 s 이하로만 튀었다
    'rate_hz': 50.0,
}


class DriveSelectorNode(Node):

    def __init__(self):
        super().__init__('drive_selector')
        self.p = declare_params(self, PARAMS)

        self.cmd = {s: None for s in SOURCES}       # 출처별 (마지막 명령, 받은 시각)
        self.lane = None                             # (중앙선 Path, 받은 시각)
        self.scan = None
        self.camera_section, self.since_s = False, None
        self.entered_s = None                        # 카메라 구간에 들어간 시각
        self.mode = None
        self.limiting = False                        # 카메라 구간 앞 속도 상한이 걸려 있는지 (로그용)

        self.pub_drive = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.pub_mode = self.create_publisher(String, '/planning/drive_mode', 10)
        for source in SOURCES:
            self.create_subscription(AckermannDriveStamped, f'/control/{source}_drive',
                                     lambda msg, s=source: self.cmd.__setitem__(s, (msg, self.now_s())), 10)
        self.create_subscription(Path, '/perception/lane_center',
                                 lambda msg: setattr(self, 'lane', (msg, self.now_s())), 10)
        self.create_subscription(LaserScan, '/scan', lambda msg: setattr(self, 'scan', msg),
                                 qos_profile_sensor_data)
        self.obstacle = {'lane': None, 'path': None}  # (장애물 거리, 받은 시각): 차선 안 / 비켜 갈 경로 위
        self.blocked, self.slowing = False, False
        self.near_since = None                       # 경로 위 장애물이 obstacle_stop_m 안으로 계속 보이기 시작한 시각
        if self.p['obstacle_stop_m'] > 0:
            for key, topic in (('lane', '/perception/lane_obstacle_m'), ('path', '/perception/path_blocked_m')):
                self.create_subscription(Float32, topic, lambda msg, k=key: self.obstacle.__setitem__(
                    k, (msg.data, self.now_s())), 10)
        self.create_timer(1.0 / self.p['rate_hz'], self.run)

    def run(self):
        p, now_s = self.p, self.now_s()
        fresh = {s: self.cmd[s] is not None and now_s - self.cmd[s][1] < p['cmd_timeout_s'] for s in SOURCES}
        lane_seen = self.lane is not None and now_s - self.lane[1] < p['lane_timeout_s']

        tape_now = self.lane is not None and now_s - self.lane[1] < p['lane_gap_s']    # 끊기지 않고 보이는 중

        # creative: 장애물을 비켜 가는 동안은 카메라 구간에서 안 나간다. 옆을 지나는 장애물이 한쪽 '벽'으로 잡혀
        # 반대쪽 물체와 함께 '양옆 벽'이 되어 gap follow(2.3 m/s)로 넘어가 폭주했다 (2026-12-10 202507·204130 bag)
        avoiding = (p['obstacle_stop_m'] > 0 and self.camera_section
                    and self.obstacle_within('lane', p['obstacle_slow_m'], now_s))
        if p['camera_only']:              # creative: 카메라 구간만 달린다. gap follow로 안 넘어가고 차선을 놓치면 선다
            self.camera_section = True
        elif self.scan is not None and not avoiding:
            s = self.scan
            left, right = walls_beside(s.ranges, s.angle_min, s.angle_increment, p['wall_near_m'],
                                       p['wall_far_m'], p['wall_along_m'], p['wall_min_points'])
            was = self.camera_section
            self.camera_section, self.since_s = section_step(
                self.camera_section, self.since_s, left, right, tape_now, now_s,
                p['switch_hold_s'] if self.camera_section else p['lane_enter_s'],
                p['enter_open_sides'],
                exit_on_walls=self.entered_s is not None and now_s - self.entered_s >= p['exit_walls_after_s'])
            if self.camera_section != was:
                self.entered_s = now_s if self.camera_section else None
                self.get_logger().info(f'카메라 구간 진입 (옆 벽 왼쪽 {left}, 오른쪽 {right})' if self.camera_section
                                       else '라이다 구간 복귀')

        near = self.obstacle_within('path', p['obstacle_stop_m'], now_s)
        self.near_since = (self.near_since or now_s) if near else None
        blocked = near and now_s - self.near_since >= p['obstacle_hold_s']
        if blocked != self.blocked:
            self.get_logger().info(f"비켜 갈 경로 위 장애물 {self.obstacle['path'][0]:.2f} m: 정지" if blocked
                                   else '경로 위 장애물 없음')
            self.blocked = blocked
        slowing = (p['obstacle_stop_m'] > 0 and self.camera_section
                   and self.obstacle_within('lane', p['obstacle_slow_m'], now_s))
        if slowing != self.slowing:
            self.get_logger().info(f"차선 안 장애물: {p['obstacle_slow_mps']} m/s로 비켜 간다" if slowing
                                   else '차선 안 장애물 지나감')
            self.slowing = slowing
        mode = select(camera_section=self.camera_section, gap_fresh=fresh['gap'],
                      lane_ok=lane_seen and fresh['lane'], lane_blocked=blocked)
        if mode != self.mode:
            self.get_logger().info(f'주행 방식: {self.mode} → {mode}')
            self.mode = mode

        in_section_s = now_s - self.entered_s if self.entered_s is not None else 0.0
        # 라이다 구간에서 since_s는 테이프가 계속 보이기 시작한 시각이다 (enter_open_sides 0)
        tape_held = self.since_s is not None and now_s - self.since_s >= p['lane_slow_s']
        limiting = speed_cap_active(self.camera_section, tape_held, in_section_s, p['entry_settle_s'],
                                    p['lane_ahead_speed_mps'])
        if limiting != self.limiting:
            self.get_logger().info(f"카메라 구간 앞·진입 직후: 속도 상한 {p['lane_ahead_speed_mps']} m/s" if limiting
                                   else '속도 상한 해제')
            self.limiting = limiting

        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        if mode != 'stop':                              # 'stop'이면 조향 0, 속도 0
            cmd = self.cmd[mode][0].drive               # 받은 메시지는 고치지 않고 값만 옮긴다
            out.drive.steering_angle = cmd.steering_angle
            out.drive.steering_angle_velocity = cmd.steering_angle_velocity
            out.drive.speed = speed_limit(speed_limit(cmd.speed, limiting, p['lane_ahead_speed_mps']),
                                          slowing, p['obstacle_slow_mps'])
            out.drive.acceleration = cmd.acceleration
            out.drive.jerk = cmd.jerk
        self.pub_drive.publish(out)
        self.pub_mode.publish(String(data=mode))

    def obstacle_within(self, key, dist_m, now_s) -> bool:
        o = self.obstacle[key]
        return o is not None and now_s - o[1] < self.p['obstacle_timeout_s'] and o[0] < dist_m

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9


def declare_params(node: Node, defaults: dict) -> dict:
    """파라미터를 dynamic typing으로 선언하고 기본값 타입으로 바꿔 dict로 돌려준다 (yaml에 2.0 대신 2를 써도 된다)."""
    return {name: type(default)(node.declare_parameter(
        name, default, ParameterDescriptor(dynamic_typing=True)).value) for name, default in defaults.items()}


def main(args=None):
    rclpy.init(args=args)
    node = DriveSelectorNode()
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
