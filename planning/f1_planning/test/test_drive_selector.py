"""카메라 구간 판단과 주행 방식 선택 규칙을 확인한다."""

import numpy as np
import pytest

from f1_planning.drive_selector_node import section_step, select, speed_limit, walls_beside

ANGLES = np.linspace(-2.618, 2.618, 1665)   # 300도 LiDAR
ALL = {'gap': True, 'raceline': True, 'lane': True}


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


def pick(camera_section=False, camera_mode='guard', overriding=False, lane_ok=True, offset_m=0.0, **fresh):
    return select(camera_section=camera_section, camera_mode=camera_mode, overriding=overriding,
                  lane_ok=lane_ok, offset_m=offset_m, fresh=dict(ALL, **fresh), enter_m=0.15, exit_m=0.05)


def test_lidar_section_priority():
    assert pick()[0] == 'raceline'
    assert pick(raceline=False)[0] == 'gap'
    assert pick(raceline=False, gap=False)[0] == 'stop'
    assert pick(offset_m=0.5)[0] == 'raceline', '라이다 구간에서는 차선을 보지 않는다'


def test_guard_hysteresis():
    assert pick(camera_section=True, offset_m=0.10) == ('raceline', False)
    assert pick(camera_section=True, offset_m=0.20) == ('lane', True)
    assert pick(camera_section=True, overriding=True, offset_m=0.10) == ('lane', True)
    assert pick(camera_section=True, overriding=True, offset_m=0.03) == ('raceline', False)


def test_guard_lane_lost_falls_back_to_raceline():
    assert pick(camera_section=True, overriding=True, lane_ok=False, offset_m=0.3)[0] == 'raceline'


def test_camera_section_without_raceline_never_uses_gap():
    # 벽이 없는 곳에서 gap follow는 빈 공간으로 간다
    assert pick(camera_section=True, raceline=False)[0] == 'lane'
    assert pick(camera_section=True, raceline=False, lane_ok=False)[0] == 'stop'
    assert pick(camera_section=True, camera_mode='section')[0] == 'lane'
    assert pick(camera_section=True, camera_mode='section', lane_ok=False)[0] == 'stop'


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
