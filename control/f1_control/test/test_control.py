"""차선 추종 계산을 ROS 없이 확인한다."""

import math

import numpy as np
import pytest

from f1_control.lane_follow_node import lane_command, lane_steering, odom_to_rear_axle, pose_at, shift_path

WHEELBASE = 0.3302


def test_lane_command_steers_toward_center():
    xs = np.linspace(0.35, 1.6, 20)
    assert lane_command(np.stack([xs, np.zeros(20)], 1), 0.9, WHEELBASE) == 0.0
    assert lane_command(np.stack([xs, np.full(20, 0.2)], 1), 0.9, WHEELBASE) > 0.05   # 중앙이 왼쪽 → 왼쪽
    assert lane_command(np.stack([xs, np.full(20, -0.2)], 1), 0.9, WHEELBASE) < -0.05


def test_lane_steering_straightens_when_center_is_stale():
    curve = np.stack([np.linspace(0.35, 1.6, 20), np.full(20, 0.3)], 1)      # 왼쪽으로 꺾어야 하는 중앙선
    fresh = lane_steering(curve, 0.05, 0.9, WHEELBASE, 0.2)
    assert fresh == lane_command(curve, 0.9, WHEELBASE) and fresh > 0.05
    assert lane_steering(curve, 0.25, 0.9, WHEELBASE, 0.2) == 0.0           # 0.2 s 넘게 안 왔으면 핸들을 편다


def test_shift_path_moves_center_by_car_motion():
    """사진을 찍은 뒤 차가 0.3 m 앞으로 가면 중앙선이 0.3 m 당겨지고, 왼쪽으로 0.1 rad 돌면 오른쪽으로 돈다."""
    ahead = np.array([[1.0, 0.2]])
    assert np.allclose(shift_path(ahead, (0.0, 0.0, 0.0), (0.3, 0.0, 0.0)), [[0.7, 0.2]])
    turned = shift_path(np.array([[1.0, 0.0]]), (0.0, 0.0, 0.0), (0.0, 0.0, 0.1))
    assert np.allclose(turned, [[math.cos(0.1), -math.sin(0.1)]])
    same = shift_path(ahead, (2.0, 1.0, 0.7), (2.0, 1.0, 0.7))           # 안 움직였으면 그대로
    assert np.allclose(same, ahead)


def test_pose_at_interpolates_and_handles_edges():
    history = [(0.0, 0.0, 0.0, 0.0), (0.1, 0.2, 0.0, 0.2)]
    assert pose_at(history, 0.05) == pytest.approx((0.1, 0.0, 0.1))
    assert pose_at(history, 0.3) == pytest.approx((0.2, 0.0, 0.2))      # 마지막보다 늦으면 마지막 자세
    assert pose_at(history, -0.01) is None                               # 기록보다 이르면 모른다
    wrap = [(0.0, 0.0, 0.0, 3.1), (0.1, 0.0, 0.0, -3.1)]                 # ±π를 넘어가도 짧은 쪽으로 보간
    assert abs(abs(pose_at(wrap, 0.05)[2]) - math.pi) < 0.01


def test_odom_to_rear_axle():
    assert odom_to_rear_axle(1.0, 0.0, 0.0, 0.17) == pytest.approx((0.83, 0.0, 0.0))
    assert odom_to_rear_axle(0.0, 1.0, math.pi / 2, 0.17) == pytest.approx((0.0, 0.83, math.pi / 2))
