"""차선 안 장애물 판정과 카메라 투영을 확인한다 (ROS 없이)."""

import os

import numpy as np
import yaml

from f1_perception.lane_obstacle_node import camera_pose, in_lane, obstacle_m, project, scan_points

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


def test_scan_points_drops_inf_and_puts_lidar_ahead_of_base_link():
    pts = scan_points([1.0, np.inf, 0.0], 0.0, np.pi / 2, LIDAR_X)
    assert np.allclose(pts, [[LIDAR_X + 1.0, 0.0]])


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
