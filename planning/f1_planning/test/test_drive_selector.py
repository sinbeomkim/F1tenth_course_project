"""카메라 구간 판단과 주행 방식 선택 규칙을 확인한다."""

import numpy as np
import pytest

from f1_planning.drive_selector_node import section_step, select, speed_limit, walls_beside

ANGLES = np.linspace(-2.618, 2.618, 1665)   # 300도 LiDAR


def scan(wall_y):
    r = np.full(ANGLES.shape, np.inf)
    s = np.sin(ANGLES)
    for y in wall_y:
        hit = np.sign(s) == np.sign(y)
        r[hit] = np.minimum(r[hit], abs(y) / np.abs(s[hit]))
    return walls_beside(r, ANGLES[0], ANGLES[1] - ANGLES[0], 0.20, 1.00, 0.50)


def test_walls_beside():
    assert scan([0.45, -0.45]) == (True, True)
    assert scan([]) == (False, False)
    assert scan([0.45]) == (True, False)
    assert scan([0.10, -0.10]) == (False, False)    # 차체 반사는 벽이 아니다


def run_section(camera, seconds, left, right, lane_seen, dt=0.02):
    since = None
    for k in range(int(seconds / dt)):
        camera, since = section_step(camera, since, left, right, lane_seen, k * dt, 0.2)
    return camera


def test_section_switching():
    assert not run_section(False, 1.0, False, False, False), '차선 없이 들어가면 안 된다'
    assert not run_section(False, 0.1, False, False, True), '0.2 s를 채워야 바꾼다'
    assert run_section(False, 0.3, False, False, True)
    assert run_section(True, 1.0, True, False, False), '한쪽 벽만으로는 안 나온다'
    assert not run_section(True, 0.3, True, True, False)


def test_lidar_section_uses_gap():
    assert select(camera_section=False, gap_fresh=True, lane_ok=True) == 'gap', '라이다 구간에서는 차선을 보지 않는다'
    assert select(camera_section=False, gap_fresh=False, lane_ok=True) == 'stop'


def test_camera_section_never_uses_gap():
    # 벽이 없는 곳에서 gap follow는 빈 공간으로 간다
    assert select(camera_section=True, gap_fresh=True, lane_ok=True) == 'lane'
    assert select(camera_section=True, gap_fresh=True, lane_ok=False) == 'stop'


@pytest.mark.parametrize('speed, camera, lane, expected', [
    (4.5, False, True, 2.0),     # 라이다 구간 + 테이프 보임 (카메라 구간 바로 앞) → 상한
    (1.5, False, True, 1.5),     # 상한보다 느리면 그대로
    (4.5, False, False, 4.5),    # 테이프 안 보임 → 그대로
    (4.5, True, True, 4.5),      # 카메라 구간 안 → 그대로
    (-1.0, False, True, -1.0),   # 후진은 그대로
])
def test_speed_limit_only_before_camera_section(speed, camera, lane, expected):
    assert speed_limit(speed, camera, lane, 2.0) == expected


def test_speed_limit_off_when_cap_is_zero():
    assert speed_limit(4.5, False, True, 0.0) == 4.5
