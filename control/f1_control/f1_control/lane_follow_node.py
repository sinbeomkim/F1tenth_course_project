#!/usr/bin/env python3
"""
제어: 인지가 낸 차선 중앙선을 Pure Pursuit로 따라간다.

입력   /perception/lane_center   nav_msgs/Path    차선 중앙선 (base_link 기준)
출력   /control/lane_drive       ackermann_msgs/AckermannDriveStamped
                                 차선을 lost_timeout_s 안에 봤을 때만 낸다. 그 사이 영상이 늦으면
                                 마지막 중앙선으로 계속 조향한다. 언제 이 명령을 쓸지는 판단 노드가 정한다.
"""

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Path
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from f1_control.pure_pursuit import point_at_distance, steering

PARAMS = {
    'wheelbase_m': 0.3302,      # bringup/f1_bringup/config/vehicle.yaml에서 온다
    'lookahead_m': 0.90,
    'speed_mps': 1.7,
    'lost_timeout_s': 0.5,
    'rate_hz': 30.0,
}


def lane_command(points: np.ndarray, lookahead_m: float, wheelbase_m: float) -> float:
    """중앙선 점들(뒤축 기준) → 조향각 [rad]."""
    return steering(*point_at_distance(points, lookahead_m), wheelbase_m)


class LaneFollowNode(Node):

    def __init__(self):
        super().__init__('lane_follow')
        self.p = declare_params(self, PARAMS)
        self.lane = None            # (중앙선 점 (N, 2), 받은 시각)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, '/control/lane_drive', 10)
        self.create_subscription(Path, '/perception/lane_center', self.on_lane, 10)
        self.create_timer(1.0 / self.p['rate_hz'], self.run)

    def on_lane(self, msg):
        points = np.array([[q.pose.position.x, q.pose.position.y] for q in msg.poses])
        if len(points):
            self.lane = (points, self.now_s())

    def run(self):
        if self.lane is None or self.now_s() - self.lane[1] > self.p['lost_timeout_s']:
            return
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.drive.steering_angle = lane_command(self.lane[0], self.p['lookahead_m'], self.p['wheelbase_m'])
        out.drive.speed = self.p['speed_mps']
        self.pub_drive.publish(out)

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9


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
