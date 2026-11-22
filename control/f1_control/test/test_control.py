"""레이스라인 추종과 차선 추종 계산을 ROS 없이 확인한다."""

import math

import numpy as np
import pytest

from f1_control.lane_follow_node import lane_command, lane_steering, odom_to_rear_axle, pose_at, shift_path
from f1_control.raceline_follow_node import PARAMS, RacelineFollower, load_raceline_csv

WHEELBASE = 0.3302
NO_SCAN = np.empty((0, 2))


def ellipse_csv(path, a=6.0, b=3.0, n=200, vx=3.0):
    """TUMFTM 형식(s; x; y; psi; kappa; vx; ax) 타원 레이스라인. 닫힌 루프라 끝점이 첫 점과 같다."""
    t = np.linspace(0.0, 2 * np.pi, n + 1)
    lines = ['# s_m; x_m; y_m; psi_rad; kappa_radpm; vx_mps; ax_mps2']
    lines += [f'{k * 0.1:.4f}; {a * math.cos(v):.6f}; {b * math.sin(v):.6f}; 0.0; 0.0; {vx}; 0.0'
              for k, v in enumerate(t)]
    path.write_text('\n'.join(lines) + '\n')
    return str(path)


def drive(follower, pose, seconds, dt=0.025, max_steer=0.36, scan=NO_SCAN):
    """뒤축 기준 자전거 모델로 달린다. (마지막 pose, 상태 목록, 레이스라인까지 최대 거리)."""
    x, y, yaw = pose
    statuses, worst = [], 0.0
    for k in range(int(seconds / dt)):
        cmd = follower.step(k * dt, (x, y, yaw), 0.0, scan)
        statuses.append(cmd.status)
        if not cmd.publish:
            break
        delta = float(np.clip(cmd.steering_rad, -max_steer, max_steer))
        x += cmd.speed_mps * math.cos(yaw) * dt
        y += cmd.speed_mps * math.sin(yaw) * dt
        yaw += cmd.speed_mps / WHEELBASE * math.tan(delta) * dt
        if k * dt > 2.0:      # 처음 2 s는 차선 합류 구간
            worst = max(worst, float(np.min(np.hypot(follower.xy[:, 0] - x, follower.xy[:, 1] - y))))
    return (x, y, yaw), statuses, worst


def make(tmp_path, **overrides):
    xy, speed = load_raceline_csv(ellipse_csv(tmp_path / 'line.csv'))
    return RacelineFollower(xy, speed, dict(PARAMS, **overrides))


def test_load_drops_repeated_end_point(tmp_path):
    xy, speed = load_raceline_csv(ellipse_csv(tmp_path / 'line.csv', n=200))
    assert xy.shape == (200, 2) and speed.shape == (200,)


def test_tracks_loop_from_offset_start(tmp_path):
    follower = make(tmp_path)
    # 레이스라인 (6, 0)에서 바깥으로 0.2 m, 반시계 방향(+y)을 보고 출발
    _, statuses, worst = drive(follower, (6.2, 0.0, math.pi / 2), seconds=25.0)
    assert set(statuses) == {'active'}
    assert worst < 0.10, f'레이스라인에서 {worst:.2f} m 벗어남'


def test_speed_scaled_and_clipped(tmp_path):
    follower = make(tmp_path, speed_scale=0.6)
    cmd = follower.step(0.0, (6.0, 0.0, math.pi / 2), 0.0, NO_SCAN)
    assert math.isclose(cmd.speed_mps, 3.0 * 0.6)


def test_obstacle_on_path_yields_then_resumes(tmp_path):
    follower = make(tmp_path, yield_hold_s=1.0)
    # 경로 위 박스: 타원의 t = 0.4 지점. 차(6, 0, 북쪽)에서 보면 약 1.17 m 앞, 0.47 m 왼쪽이다
    t = 0.4
    bx, by = 3.0 * math.sin(t), 6.0 - 6.0 * math.cos(t)
    box = np.array([[bx + 0.02 * k, by] for k in range(5)])
    pose = (6.0, 0.0, math.pi / 2)
    assert follower.step(0.0, pose, 0.0, box).status == 'blocked'
    assert follower.step(0.5, pose, 0.0, NO_SCAN).status == 'blocked', 'yield_hold_s 동안은 비켜 있는다'
    assert follower.step(1.1, pose, 0.0, NO_SCAN).status == 'active'


def test_wall_beside_path_is_not_obstacle(tmp_path):
    follower = make(tmp_path)
    wall = np.array([[0.5 + 0.1 * k, -0.40] for k in range(20)])   # 경로 옆 0.40 m 벽 (띠 반폭 0.255 밖)
    assert follower.step(0.0, (6.0, 0.0, math.pi / 2), 0.0, wall).status == 'active'


def test_bad_pose_yields(tmp_path):
    follower = make(tmp_path)
    assert follower.step(0.0, None, math.inf, NO_SCAN).status == 'no_pose'
    assert follower.step(0.0, (6.0, 0.0, 0.0), 1.0, NO_SCAN).status == 'pose_stale'
    assert follower.step(0.0, (0.0, 0.0, 0.0), 0.0, NO_SCAN).status == 'off_line'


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
