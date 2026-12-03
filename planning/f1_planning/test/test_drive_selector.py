"""카메라 구간 판단과 주행 방식 선택 규칙을 확인한다."""

import numpy as np
import pytest

from f1_planning.drive_selector_node import section_step, select, speed_limit, walls_beside

ANGLES = np.linspace(-2.618, 2.618, 1665)   # 300도 LiDAR


def scan(wall_y, far_m=1.0, *, entry_far_m=None):
    r = np.full(ANGLES.shape, np.inf)
    s = np.sin(ANGLES)
    for y in wall_y:
        hit = np.sign(s) == np.sign(y)
        r[hit] = np.minimum(r[hit], abs(y) / np.abs(s[hit]))
    return walls_beside(r, ANGLES[0], ANGLES[1] - ANGLES[0], 0.20, far_m, 0.50,
                        entry_far_m=entry_far_m)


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


@pytest.mark.parametrize('initial, walls, expected', [
    (False, [1.10], True),           # 한쪽만 0.90~1.30 m에 있으면 카메라 진입
    (False, [-1.10], True),
    (False, [0.80], False),          # 진입 거리 안에 있는 물체
    (True, [0.50, -1.10], False),    # 통로 한쪽에 치우쳐도 라이다 복귀
    (True, [0.50, -1.40], True),     # 복귀 범위 밖에 있는 반대쪽 벽
    (False, [1.10, -1.20], False),   # 양옆이 두 기준 사이에 있으면 통로 판정 유지
    (True, [1.10, -1.20], False),
])
def test_separate_entry_and_return_ranges(initial, walls, expected):
    entry_walls = scan(walls, 1.30, entry_far_m=0.90)
    return_walls = scan(walls, 1.30)
    camera, since = initial, None
    changes = []
    for k in range(51):
        left, right = return_walls if camera else entry_walls
        next_camera, since = section_step(camera, since, left, right, True, k * 0.02, 0.2)
        if next_camera != camera:
            changes.append(next_camera)
        camera = next_camera
    assert camera is expected
    assert changes == ([expected] if initial != expected else [])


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
