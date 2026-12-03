"""장애물을 바짝 지나간 뒤 caution_time 동안 caution_speed 이하로 가는지 확인한다."""

import importlib.util
import os

import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import LaserScan

spec = importlib.util.spec_from_file_location(
    'reactive_node', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'reactive_node.py'))
rn = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rn)

DT = 0.05


@pytest.fixture()
def node():
    rclpy.init()
    n = rn.ReactiveFollowGap()
    n.max_speed, n.min_speed = 2.5, 1.0
    n.tick = lambda: DT
    n.sent = []
    n.publish_drive = lambda steer, speed: n.sent.append(speed)
    yield n
    n.destroy_node()
    rclpy.shutdown()


def scan(side_point_m=None):
    """실차 LiDAR 모양(1262빔, ±150°). 사방 5 m가 비었고, side_point_m를 주면 차 바로 왼쪽(90°)에 점 하나."""
    m = LaserScan()
    m.angle_min, m.angle_max, n = -2.618, 2.618, 1262
    m.angle_increment = (m.angle_max - m.angle_min) / (n - 1)
    m.range_min, m.range_max = 0.01, 50.0
    ranges = np.full(n, 5.0)
    if side_point_m is not None:
        i = int(round((np.pi / 2 - m.angle_min) / m.angle_increment))
        ranges[i - 1:i + 2] = side_point_m
    m.ranges = ranges.tolist()
    return m


def drive(node, msg, seconds):
    for _ in range(int(round(seconds / DT))):
        node.lidar_callback(msg)
    return node.sent[-1]


def test_slow_for_a_while_after_passing_close(node):
    assert drive(node, scan(), 1.5) > 2.0                   # 빈 곳에서는 빠르게
    # 2026-12-04 실차: 첫 장애물을 0.03~0.05 m로 지나고 1초 뒤 2.47 m/s로 두 번째 장애물에 부딪혔다
    beside = node.car_half_width + 0.05                     # 차 옆면에서 0.05 m (LiDAR 바로 옆)
    assert drive(node, scan(beside), 0.1) <= node.caution_speed + 1e-6
    assert drive(node, scan(), 1.2) <= node.caution_speed + 1e-6    # 지나간 뒤에도 1.5 s는 유지
    assert drive(node, scan(), 0.6) > node.caution_speed           # 그 뒤에는 다시 빨라진다


def test_ordinary_wall_distance_does_not_slow(node):
    # 평소 파이프 통로 벽은 차 옆면에서 0.13 m 이상이다
    drive(node, scan(), 1.5)
    assert drive(node, scan(node.car_half_width + 0.13), 0.5) > 2.0
