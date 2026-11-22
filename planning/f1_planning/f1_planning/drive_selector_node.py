#!/usr/bin/env python3
"""
판단: 제어 노드 셋의 명령 중 지금 쓸 것 하나를 골라 /drive로 보낸다.

입력   /scan                      sensor_msgs/LaserScan        카메라 구간 판단 (양옆 벽)
       /perception/lane_center    nav_msgs/Path                차선이 보이는지, 중앙에서 얼마나 벗어났는지
       /control/gap_drive         ackermann_msgs/AckermannDriveStamped   gap follow
       /control/raceline_drive    〃                           레이스라인 추종 (쓸 수 없으면 안 낸다)
       /control/lane_drive        〃                           차선 추종 (차선이 보일 때만 낸다)
출력   /drive                     〃                           차(실차 mux의 navigation 입력, 시뮬 bridge)
       /planning/drive_mode       std_msgs/String              gap / raceline / lane / stop

고르는 규칙 (select)
    라이다 구간  : 레이스라인 → 없으면 gap follow → 둘 다 없으면 정지
    카메라 구간  : camera_mode = guard   레이스라인으로 달리다 차선 중앙에서 guard_enter_m보다
                                         벗어나면 차선 추종, guard_exit_m 안으로 돌아오면 레이스라인
                   camera_mode = section 구간 전체를 차선 추종
                   레이스라인이 없으면 guard도 구간 전체를 차선 추종에 맡긴다. 벽이 없는 곳에서
                   gap follow는 넓은 빈 공간으로 차를 끌고 가기 때문이다. 차선도 없으면 정지.
    카메라 구간 판단 (section_step): 양옆 다 비고 + 차선이 보이면 들어가고, 양옆 다 벽이면
                   나온다. 한쪽만 보이면 그대로. 둘 다 switch_hold_s 동안 이어져야 바꾼다.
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

SOURCES = ('gap', 'raceline', 'lane')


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


def select(*, camera_section, camera_mode, overriding, lane_ok, offset_m, fresh, enter_m, exit_m) -> tuple:
    """
    쓸 명령 ('gap' | 'raceline' | 'lane' | 'stop')과 다음 overriding을 돌려준다.
    fresh = {'gap': bool, 'raceline': bool, 'lane': bool} 최근 명령이 있는지.
    lane_ok = 차선이 보이고 차선 추종 명령도 있음. overriding = guard 개입 중.
    """
    if not camera_section:
        return ('raceline' if fresh['raceline'] else 'gap' if fresh['gap'] else 'stop'), False
    if camera_mode == 'section' or not fresh['raceline']:
        return ('lane' if lane_ok else 'stop'), False
    if not lane_ok:
        return 'raceline', False
    if overriding:
        engaged = abs(offset_m) >= exit_m      # 중앙 가까이 돌아올 때까지 붙잡는다
    else:
        engaged = abs(offset_m) > enter_m      # 충분히 벗어나야 개입한다
    return ('lane', True) if engaged else ('raceline', False)


# =====================================================================
# 노드
# =====================================================================

def speed_limit(speed, camera_section, lane_seen, cap) -> float:
    """카메라 구간 밖에서 차선이 보이면 속도를 cap 이하로. cap이 0 이하면 끔. 구간 안, 차선 안 보임, 후진은 그대로."""
    return min(speed, cap) if cap > 0 and lane_seen and not camera_section else speed


PARAMS = {
    'camera_mode': 'guard',     # guard | section
    'lane_ahead_speed_mps': 3.0,
    'guard_enter_m': 0.15,
    'guard_exit_m': 0.05,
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
        if self.p['camera_mode'] not in ('guard', 'section'):
            self.get_logger().fatal(f"camera_mode는 guard 또는 section (지금 {self.p['camera_mode']!r})")
            raise SystemExit(1)

        self.cmd = {s: None for s in SOURCES}       # 출처별 (마지막 명령, 받은 시각)
        self.lane = None                             # (중앙선 Path, 받은 시각)
        self.scan = None
        self.camera_section, self.since_s = False, None
        self.overriding = False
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
        offset_m = self.lane[0].poses[0].pose.position.y if lane_seen and self.lane[0].poses else 0.0

        if self.scan is not None:
            s = self.scan
            left, right = walls_beside(s.ranges, s.angle_min, s.angle_increment, p['wall_near_m'],
                                       p['wall_far_m'], p['wall_along_m'], p['wall_min_points'])
            was = self.camera_section
            self.camera_section, self.since_s = section_step(
                self.camera_section, self.since_s, left, right, lane_seen, now_s, p['switch_hold_s'])
            if self.camera_section != was:
                self.get_logger().info('카메라 구간 진입' if self.camera_section else '라이다 구간 복귀')

        mode, self.overriding = select(
            camera_section=self.camera_section, camera_mode=p['camera_mode'], overriding=self.overriding,
            lane_ok=lane_seen and fresh['lane'], offset_m=offset_m, fresh=fresh,
            enter_m=p['guard_enter_m'], exit_m=p['guard_exit_m'])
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
