"""차선 안 장애물 판정과 카메라 투영을 확인한다 (ROS 없이)."""

import os

import numpy as np
import yaml

from f1_perception.lane_obstacle_node import (
    avoid_offset, camera_pose, extend_path, in_lane, obstacle_m, project, scan_points,
)

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
VEHICLE = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'bringup', 'f1_bringup', 'config', 'vehicle.yaml')
LIDAR_X = 0.275
STRAIGHT = np.array([[0.6, 0.0], [2.0, 0.0]])


def load(path):
    with open(path) as f:
        return yaml.safe_load(f)


def test_box_in_lane_is_obstacle_and_beside_lane_is_not():
    box = np.c_[np.full(5, 1.5), np.linspace(-0.1, 0.1, 5)]          # 앞 1.5 m, 차선 가운데
    wall = np.c_[np.linspace(0.5, 2.0, 20), np.full(20, 0.70)]        # 차선(폭 1.1) 밖 왼쪽
    pts = np.vstack([box, wall])
    inside = in_lane(pts, STRAIGHT, 0.30, LIDAR_X, 2.5)
    assert inside[:5].all() and not inside[5:].any()
    assert abs(obstacle_m(pts, inside, LIDAR_X) - (1.5 - LIDAR_X)) < 1e-9


def test_follows_curved_lane_and_ignores_single_point():
    curve = np.array([[0.6, 0.0], [1.2, 0.2], [2.0, 0.6]])            # 왼쪽으로 휘는 차선
    pts = np.array([[1.8, 0.5], [1.8, 0.52], [1.8, 0.54], [1.8, -0.1]])  # 휜 차선 안 3점, 직선이면 안인 1점
    inside = in_lane(pts, curve, 0.30, LIDAR_X, 2.5)
    assert inside.tolist() == [True, True, True, False]
    assert obstacle_m(pts[:1], np.array([True]), LIDAR_X) == float('inf')    # 점 하나는 잡음


def test_ignores_points_beyond_visible_lane():
    short = np.array([[0.6, 0.0], [1.2, 0.0]])                        # 차선이 1.2 m까지만 보임 (출구 덕트 앞)
    pts = np.c_[np.full(3, 1.6), np.zeros(3)]
    assert not in_lane(pts, short, 0.30, LIDAR_X, 2.5).any()


def test_scan_points_drops_inf_and_own_body():
    assert np.allclose(scan_points([1.0, np.inf, 0.0], 0.0, np.pi / 2, LIDAR_X), [[LIDAR_X + 1.0, 0.0]])
    # 앞 1 m, 바로 뒤 0.1 m (차체), 왼쪽 0.5 m: 각도 0, π/2, π 순서라 왼쪽이 가운데
    got = scan_points([1.0, 0.5, 0.1], 0.0, np.pi / 2, LIDAR_X)
    assert np.allclose(got, [[LIDAR_X + 1.0, 0.0], [LIDAR_X, 0.5]])   # 뒤 0.1 m는 차체라 빠진다


def test_avoid_goes_to_wider_side_and_keeps_it():
    lane_half = 0.55
    box_right = np.linspace(-0.40, -0.10, 5)                           # 장애물이 오른쪽에 붙어 있다
    offset, side = avoid_offset(box_right, lane_half)
    assert side == 1 and abs(offset - (-0.10 + 0.55) / 2) < 1e-9      # 왼쪽 빈 공간 [-0.10, 0.55]의 가운데
    centered = np.linspace(-0.15, 0.15, 5)
    assert avoid_offset(centered, lane_half, side=-1)[1] == -1         # 고른 쪽은 유지
    assert abs(avoid_offset(centered, lane_half, side=-1)[0] - (-0.35)) < 1e-9
    # 오른쪽으로 정했는데 가까이 가 보니 장애물이 오른쪽 테이프 근처(-0.45)까지 차 있다 → 넓은 왼쪽으로 바꾼다
    wide_right = np.linspace(-0.45, 0.0, 5)
    assert avoid_offset(wide_right, lane_half, side=-1, min_gap=0.40)[1] == 1


def test_extend_path_follows_last_direction_and_finds_farther_obstacle():
    curve = np.array([[0.6, 0.0], [0.8, -0.05], [1.0, -0.15], [1.2, -0.30]])   # 오른쪽으로 휘며 1.2 m까지만 보임
    ext = extend_path(curve, 0.5, back=1)
    step = (curve[-1] - curve[-2]) / np.hypot(*(curve[-1] - curve[-2]))
    assert np.allclose(ext[-1], curve[-1] + 0.5 * step)
    box = np.c_[np.full(3, 1.5), np.full(3, -0.50)]                              # 휜 방향 끝 너머 상자
    assert not in_lane(box, curve, 0.45, LIDAR_X, 2.5).any()
    assert in_lane(box, ext, 0.45, LIDAR_X, 2.5).all()
    assert extend_path(np.array([[1.0, 0.0], [0.9, 0.3]]), 0.5) is not None      # 뒤로 휘면 그대로 (dx <= 0)
    assert len(extend_path(np.array([[1.0, 0.0], [0.9, 0.3]]), 0.5)) == 2


def test_shifted_path_is_clear_when_gap_is_wide_enough():
    box = np.c_[np.full(5, 1.2), np.linspace(-0.15, 0.15, 5)]          # 차선 가운데 폭 0.3 m 상자 → 양쪽 빈 폭 0.40
    offset, _ = avoid_offset(box[:, 1], 0.55)
    assert not in_lane(box, STRAIGHT + [0.0, offset], 0.20, LIDAR_X, 2.5).any()   # 비켜 간 경로는 비었다
    assert in_lane(box, STRAIGHT, 0.20, LIDAR_X, 2.5).all()                       # 원래 경로는 막혔다


def test_camera_pose_matches_lane_detection_floor_calibration():
    """lane_detection.yaml의 바닥 4점 픽셀은 vehicle.yaml extrinsic으로 투영해 만든 값이다 (왜곡 포함)."""
    v = load(VEHICLE)['/**']['ros__parameters']
    info = load(os.path.join(CONFIG, 'camera_info.yaml'))
    lane = load(os.path.join(CONFIG, 'lane_detection.yaml'))['/**']['ros__parameters']
    K = np.array(info['camera_matrix']['data'], float).reshape(3, 3)
    D = np.array(info['distortion_coefficients']['data'], float)
    ground = np.array(lane['calib_ground'], float).reshape(4, 2)
    uv = project(np.c_[ground, np.zeros(4)], *camera_pose(v), K, D)
    err = np.linalg.norm(uv - np.array(lane['calib_pixels']).reshape(4, 2), axis=1)
    assert err.max() < 15.0, err
