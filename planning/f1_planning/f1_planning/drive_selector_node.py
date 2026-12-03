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
    카메라 구간 진입은 차선이 보이고 양옆 wall_entry_far_m 안이 비어야 한다. 양쪽 모두
    wall_far_m 안에서 벽이 잡히면 파이프 통로로 판단해 라이다 구간을 유지하거나 복귀한다.
    전환 조건이 switch_hold_s 동안 이어져야 구간을 바꾼다.
    속도 상한 (speed_limit): 라이다 구간에서 노란 테이프(차선)가 보이면 = 카메라 구간 바로 앞이면
                   속도를 lane_ahead_speed_mps 이하로 자른다. 빠르게 들어가면 구간 판단이 바뀌기 전까지
                   gap follow가 벽 없는 곳에서 차를 차선 밖으로 돌린다. 카메라 구간 안에서는 자르지 않는다.
                   lane_ahead_speed_mps가 0이면 끈다.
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
from std_msgs.msg import String

SOURCES = ('gap', 'lane')


# =====================================================================
# 계산 (ROS 없음, test/test_drive_selector.py가 직접 부른다)
# =====================================================================

def walls_beside(ranges, angle_min, angle_increment, near_m, far_m, along_m, min_points=3,
                 *, entry_far_m=None) -> tuple:
    """
    LiDAR 옆쪽 띠 안에 벽 점이 있는지 (왼쪽, 오른쪽).
    앞뒤 |x| < along_m, 옆 near_m < |y| < far_m인 점을 센다. 진입 검사에서는 한쪽 벽에
    entry_far_m를 쓴다. 양쪽 벽이 복귀 범위 안에 있으면 통로 판정을 우선해 모드 반복 전환을 막는다.
    """
    r = np.nan_to_num(np.asarray(ranges, dtype=float), nan=0.0, posinf=0.0, neginf=0.0)
    a = angle_min + angle_increment * np.arange(len(r))
    x, y = r * np.cos(a), r * np.sin(a)
    side_y = y[(np.abs(x) < along_m) & (np.abs(y) > near_m)]
    left, right = side_y[side_y > 0], -side_y[side_y < 0]

    def within(distance):
        return (bool(np.count_nonzero(left < distance) >= min_points),
                bool(np.count_nonzero(right < distance) >= min_points))

    walls = within(far_m)
    if entry_far_m is None or entry_far_m == far_m or all(walls):
        return walls
    return within(entry_far_m)


def section_step(camera, since_s, left, right, lane_seen, now_s, hold_s) -> tuple:
    """
    카메라 구간 상태 한 스텝. (camera, since_s)를 돌려준다.
    since_s는 '바꾸고 싶은 상태'가 시작된 시각이다. 차선 조건이 있어야 라이다 구간의 넓은
    코너를 카메라 구간으로 착각하지 않는다.
    """
    want = (left and right) if camera else (not left and not right and lane_seen)
    if not want:
        return camera, None
    since_s = now_s if since_s is None else since_s
    if now_s - since_s >= hold_s:
        return not camera, None
    return camera, since_s


def select(*, camera_section, gap_fresh, lane_ok) -> str:
    """
    쓸 명령 'gap' | 'lane' | 'stop'.
    gap_fresh = 최근 gap follow 명령이 있음. lane_ok = 차선이 보이고 차선 추종 명령도 있음.
    """
    if camera_section:
        return 'lane' if lane_ok else 'stop'
    return 'gap' if gap_fresh else 'stop'


# =====================================================================
# 노드
# =====================================================================

def speed_limit(speed, camera_section, lane_seen, cap) -> float:
    """카메라 구간 밖에서 차선이 보이면 속도를 cap 이하로. cap이 0 이하면 끔. 구간 안, 차선 안 보임, 후진은 그대로."""
    return min(speed, cap) if cap > 0 and lane_seen and not camera_section else speed


PARAMS = {
    'lane_ahead_speed_mps': 3.0,
    'lane_timeout_s': 0.5,
    'cmd_timeout_s': 0.2,
    'wall_near_m': 0.20,
    'wall_far_m': 1.30,
    'wall_along_m': 0.50,
    'wall_min_points': 3,
    'switch_hold_s': 0.2,
    'rate_hz': 50.0,
}


class DriveSelectorNode(Node):

    def __init__(self):
        super().__init__('drive_selector')
        self.p = declare_params(self, PARAMS)
        # 기존 YAML은 진입과 복귀 모두 그 파일의 wall_far_m를 쓴다.
        self.p.update(declare_params(self, {'wall_entry_far_m': self.p['wall_far_m']}))

        self.cmd = {s: None for s in SOURCES}       # 출처별 (마지막 명령, 받은 시각)
        self.lane = None                             # (중앙선 Path, 받은 시각)
        self.scan = None
        self.camera_section, self.since_s = False, None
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
        self.create_timer(1.0 / self.p['rate_hz'], self.run)

    def run(self):
        p, now_s = self.p, self.now_s()
        fresh = {s: self.cmd[s] is not None and now_s - self.cmd[s][1] < p['cmd_timeout_s'] for s in SOURCES}
        lane_seen = self.lane is not None and now_s - self.lane[1] < p['lane_timeout_s']

        if self.scan is not None:
            s = self.scan
            left, right = walls_beside(s.ranges, s.angle_min, s.angle_increment, p['wall_near_m'],
                                       p['wall_far_m'], p['wall_along_m'], p['wall_min_points'],
                                       entry_far_m=None if self.camera_section else p['wall_entry_far_m'])
            was = self.camera_section
            self.camera_section, self.since_s = section_step(
                self.camera_section, self.since_s, left, right, lane_seen, now_s, p['switch_hold_s'])
            if self.camera_section != was:
                self.get_logger().info('카메라 구간 진입' if self.camera_section else '라이다 구간 복귀')

        mode = select(camera_section=self.camera_section, gap_fresh=fresh['gap'],
                      lane_ok=lane_seen and fresh['lane'])
        if mode != self.mode:
            self.get_logger().info(f'주행 방식: {self.mode} → {mode}')
            self.mode = mode

        limiting = p['lane_ahead_speed_mps'] > 0 and lane_seen and not self.camera_section
        if limiting != self.limiting:
            self.get_logger().info(f"차선 보임: 속도 상한 {p['lane_ahead_speed_mps']} m/s" if limiting
                                   else '속도 상한 해제')
            self.limiting = limiting

        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        if mode != 'stop':                              # 'stop'이면 조향 0, 속도 0
            cmd = self.cmd[mode][0].drive               # 받은 메시지는 고치지 않고 값만 옮긴다
            out.drive.steering_angle = cmd.steering_angle
            out.drive.steering_angle_velocity = cmd.steering_angle_velocity
            out.drive.speed = speed_limit(cmd.speed, self.camera_section, lane_seen, p['lane_ahead_speed_mps'])
            out.drive.acceleration = cmd.acceleration
            out.drive.jerk = cmd.jerk
        self.pub_drive.publish(out)
        self.pub_mode.publish(String(data=mode))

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
