"""시뮬 가상 카메라의 투영을 확인한다 (ROS 없이)."""

import numpy as np
import pytest

from f1_perception.lane_detection_node import ground_homography, yellow_mask
from f1_perception.sim_camera_node import (
    CALIB_GROUND, add_noise, base_floor_to_pixel, calib_pixels, camera_in_world, noise_pool, obstacle_faces,
    pose_before, render, sky_rows, world_floor_to_pixel,
)

# 수업 카메라 내부값 (config/camera_info.yaml), 장착은 vehicle.yaml 값 (캠 마운트 v3, 25°)
K = np.array([[1044.31, 0.0, 967.29], [0.0, 1040.73, 592.03], [0.0, 0.0, 1.0]])
SIZE = (1920, 1200)
MOUNT = (0.255, 0.24, np.radians(25.0))
YELLOW, FLOOR = (20, 215, 240), (105, 108, 112)


def project(H, x, y):
    u, v, w = H @ np.array([x, y, 1.0])
    return u / w, v / w


def test_point_straight_ahead_matches_pinhole_geometry():
    """앞 1.25 m 바닥 점: 가운데 열, 행은 카메라에서 내려다본 각도로 정해진다."""
    u, v = project(base_floor_to_pixel(MOUNT, K), 1.25, 0.0)
    below_axis = np.arctan2(MOUNT[1], 1.25 - MOUNT[0]) - MOUNT[2]
    assert u == pytest.approx(K[0, 2], abs=1e-6)
    assert v == pytest.approx(K[1, 2] + K[1, 1] * np.tan(below_axis), abs=1e-6)


def test_left_is_left_and_symmetric():
    H = base_floor_to_pixel(MOUNT, K)
    (ul, vl), (ur, vr) = project(H, 1.2, 0.3), project(H, 1.2, -0.3)
    assert ul < K[0, 2] < ur
    assert ul - K[0, 2] == pytest.approx(K[0, 2] - ur) and vl == pytest.approx(vr)


def test_world_pose_turns_into_base_frame():
    """맵에서 (2, 3)에 +y를 보고 선 차: 맵 (2, 4.25)는 차 앞 1.25 m와 같은 픽셀."""
    world = world_floor_to_pixel((2.0, 3.0, np.pi / 2), MOUNT, K)
    assert project(world, 2.0, 4.25) == pytest.approx(project(base_floor_to_pixel(MOUNT, K), 1.25, 0.0))


def test_calib_round_trip_through_lane_detection_homography():
    """가상 카메라로 만든 보정값을 lane_detection 호모그래피에 넣으면 바닥 좌표가 그대로 돌아온다."""
    H_pix = base_floor_to_pixel(MOUNT, K)
    H_ground = ground_homography(calib_pixels(MOUNT, K), CALIB_GROUND)
    for x, y in [(0.6, 0.0), (1.0, 0.85), (1.5, -0.7), (2.0, 0.3)]:
        u, v = project(H_pix, x, y)
        gx, gy, gw = H_ground @ np.array([u, v, 1.0])
        assert (gx / gw, gy / gw) == pytest.approx((x, y), abs=1e-6)


def pixel_of(point, pose=(0.0, 0.0, 0.0)):
    """맵 3D 점 → 정수 픽셀 (u, v)."""
    R, cam = camera_in_world(pose, MOUNT)
    u, v, w = K @ (R @ (np.asarray(point, float) - cam))
    return int(round(u / w)), int(round(v / w))


def plain_floor():
    return np.full((400, 500, 3), FLOOR, np.uint8), {'resolution': 0.01, 'origin': [-1.0, -2.0, 0.0]}


def test_box_stands_up_above_horizon_and_is_not_yellow():
    """앞 1.3 m의 0.4 m 정육면체: 높이 0.3 m(카메라보다 위) 앞면 점이 지평선 위에 주황으로 보이고, 노랑으로 안 잡힌다."""
    floor, meta = plain_floor()
    meta.update(boxes=[[[1.3, 0.2], [1.3, -0.2], [1.7, -0.2], [1.7, 0.2]]], box_height_m=0.4)
    img = render(floor, meta, (0.0, 0.0, 0.0), MOUNT, K, SIZE, obstacle_faces(meta))
    u, v = pixel_of((1.3, 0.0, 0.3))
    assert sky_rows(MOUNT, K, SIZE[1])[v]
    b, g, r = (int(c) for c in img[v, u])
    assert b < g < r and r - b > 60                    # 주황 (바닥 회색은 r - b 7, 하늘은 b > r). 앞면은 그늘이라 어둡다
    assert not yellow_mask(img, (18, 50, 120), (36, 255, 255)).any()


def test_duct_beside_camera_is_clipped_and_rises_above_horizon():
    """차 옆을 뒤에서 앞으로 지나는 지름 0.3 m 덕트(일부는 카메라 뒤): 에러 없이 그려지고, 꼭대기 근처가
    지평선 위(= 카메라보다 높다)에 하늘이 아닌 덕트 색으로 보인다. 아래쪽 틈의 바닥은 그대로 바닥이다."""
    floor, meta = plain_floor()
    meta.update(pipes=[[[-1.0, 0.95], [0.0, 0.95], [1.0, 0.95], [2.0, 0.95], [3.0, 0.95]]], pipe_diameter_m=0.3)
    img = render(floor, meta, (0.0, 0.0, 0.0), MOUNT, K, SIZE, obstacle_faces(meta))
    bare = render(floor, meta, (0.0, 0.0, 0.0), MOUNT, K, SIZE)   # 덕트 없이
    u, v = pixel_of((2.0, 0.95, 0.29))
    assert sky_rows(MOUNT, K, SIZE[1])[v]
    assert int(img[v, u][2]) > 140 and (img[v, u] != bare[v, u]).any()   # 밝은 은색, 하늘색 아님
    u, v = pixel_of((2.0, 0.70, 0.0))                  # 덕트 안쪽 면(0.80)보다 안쪽 바닥
    assert (img[v, u] == bare[v, u]).all()


def test_noise_has_requested_spread_on_every_channel_and_saturates():
    noise = noise_pool((120, 160, 3), 4.0, count=1)[0]
    d = add_noise(np.full((120, 160, 3), 110, np.uint8), noise).astype(float) - 110
    assert abs(d.mean()) < 0.2
    for c in range(3):
        assert d[..., c].std() == pytest.approx(4.0, rel=0.1)
    bright = add_noise(np.full((120, 160, 3), 250, np.uint8), noise)
    assert bright.min() > 200 and bright.max() == 255        # 255를 넘으면 잘리고, 0으로 넘어가지 않는다


def test_pose_before_picks_latest_at_or_before_time():
    history = [(0.00, 'a'), (0.01, 'b'), (0.02, 'c'), (0.03, 'd')]
    assert pose_before(history, 0.025) == 'c'
    assert pose_before(history, 0.03) == 'd'
    assert pose_before(history, -1.0) == 'a'                 # 기록이 아직 짧으면 가장 오래된 것


def test_render_puts_tape_where_projected_and_fills_sky():
    """맵 y = +0.5에 가로 노란 줄이 있는 바닥: 차 앞 1.2 m 왼쪽 0.5 m 픽셀이 노랗고 정면은 아니다."""
    res, origin = 0.01, [-1.0, -2.0, 0.0]
    floor = np.full((400, 500, 3), FLOOR, np.uint8)            # 맵 x -1~4 m, y -2~2 m
    row = int(round(399 - (0.5 - origin[1]) / res))            # 행 0 = y가 가장 큰 쪽
    floor[row - 2:row + 3] = YELLOW
    meta = {'resolution': res, 'origin': origin}
    img = render(floor, meta, (0.0, 0.0, 0.0), MOUNT, K, SIZE)
    mask = yellow_mask(img, (18, 50, 120), (36, 255, 255))

    H = base_floor_to_pixel(MOUNT, K)
    u, v = (int(round(c)) for c in project(H, 1.2, 0.5))
    assert mask[v - 3:v + 4, u - 3:u + 4].any()
    u, v = (int(round(c)) for c in project(H, 1.2, 0.0))
    assert not mask[v, u]
    assert sky_rows(MOUNT, K, SIZE[1])[0] and not sky_rows(MOUNT, K, SIZE[1])[-1]
    assert tuple(img[0, 0]) == (180, 175, 170)
