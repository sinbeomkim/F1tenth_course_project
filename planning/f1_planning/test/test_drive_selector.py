"""카메라 구간 판단과 주행 방식 선택 규칙을 확인한다."""

import numpy as np
import pytest

from f1_planning.drive_selector_node import section_step, select, speed_cap_active, speed_limit, walls_beside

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


def run_section(camera, seconds, left, right, lane_seen, dt=0.02, open_sides=2):
    since = None
    for k in range(int(seconds / dt)):
        camera, since = section_step(camera, since, left, right, lane_seen, k * dt, 0.2, open_sides)
    return camera


def test_section_switching():
    assert not run_section(False, 1.0, False, False, False), '차선 없이 들어가면 안 된다'
    assert not run_section(False, 0.1, False, False, True), '0.2 s를 채워야 바꾼다'
    assert run_section(False, 0.3, False, False, True)
    assert run_section(True, 1.0, True, False, False), '한쪽 벽만으로는 안 나온다'
    assert not run_section(True, 0.3, True, True, False)


def test_enter_on_tape_alone_and_stay_between_walls():
    assert run_section(False, 0.3, True, True, True, open_sides=0), '벽이 있어도 테이프만 보고 들어간다'
    assert run_section(True, 1.0, True, True, True), '테이프가 보이는 동안은 양옆이 벽이어도 안 나온다'


def test_exit_on_walls_even_with_tape():
    # 출구 테이프가 파이프 입구까지 이어진다: 들어간 뒤 충분히 지났으면 테이프가 보여도 양옆 벽으로 나온다
    def run(exit_on_walls, seconds=0.3, dt=0.02):
        camera, since = True, None
        for k in range(int(seconds / dt)):
            camera, since = section_step(camera, since, True, True, True, k * dt, 0.2, 0, exit_on_walls=exit_on_walls)
        return camera
    assert not run(True), '양옆 벽이면 테이프가 보여도 나온다'
    assert run(False), '끄면 예전처럼 테이프가 보이는 동안 안 나온다'


def test_enter_when_one_wall_ends():
    # enter_open_sides 1: 한쪽 벽이 먼저 끝나면 그때 넘겨받는다 (gap follow가 빈 쪽으로 차를 돌리기 전에)
    assert run_section(False, 0.3, True, False, True, open_sides=1)
    assert run_section(False, 0.3, False, True, True, open_sides=1)
    assert not run_section(False, 0.3, True, False, True, open_sides=2), '2면 예전처럼 양쪽 다 비어야 한다'
    assert not run_section(False, 1.0, True, False, False, open_sides=1), '차선이 안 보이면 안 들어간다'
    assert not run_section(False, 1.0, True, True, True, open_sides=1), '양옆 다 벽(통로 안)이면 안 들어간다'
    assert run_section(True, 1.0, True, False, True, open_sides=1), '나오는 기준은 그대로: 한쪽 벽으로는 안 나온다'


def test_lidar_section_uses_gap():
    assert select(camera_section=False, gap_fresh=True, lane_ok=True) == 'gap', '라이다 구간에서는 차선을 보지 않는다'
    assert select(camera_section=False, gap_fresh=False, lane_ok=True) == 'stop'


def test_camera_section_never_uses_gap():
    # 벽이 없는 곳에서 gap follow는 빈 공간으로 간다
    assert select(camera_section=True, gap_fresh=True, lane_ok=True) == 'lane'
    assert select(camera_section=True, gap_fresh=True, lane_ok=False) == 'stop'


def test_lane_obstacle_stops_only_in_camera_section():
    assert select(camera_section=True, gap_fresh=True, lane_ok=True, lane_blocked=True) == 'stop'
    assert select(camera_section=False, gap_fresh=True, lane_ok=True, lane_blocked=True) == 'gap'


@pytest.mark.parametrize('camera, lane, in_section_s, expected', [
    (False, True, 0.0, True),    # 라이다 구간 + 테이프 보임 (카메라 구간 바로 앞) → 상한
    (False, False, 0.0, False),  # 테이프 안 보임 → 그대로
    (True, True, 0.5, True),     # 카메라 구간에 들어간 지 settle 1.0 s 안 → 상한 유지
    (True, False, 0.5, True),    # 〃 (차선 순간 끊김과 상관없이)
    (True, True, 1.5, False),    # settle 지남 → 차선 추종 속도 그대로
])
def test_speed_cap_before_and_just_after_entry(camera, lane, in_section_s, expected):
    assert speed_cap_active(camera, lane, in_section_s, 1.0, 1.5) == expected


def test_speed_cap_off_when_cap_is_zero():
    assert not speed_cap_active(False, True, 0.0, 1.0, 0.0)
    assert not speed_cap_active(True, True, 0.0, 1.0, 0.0)


@pytest.mark.parametrize('speed, active, expected', [
    (2.5, True, 1.5),     # 상한
    (1.3, True, 1.3),     # 상한보다 느리면 그대로
    (2.5, False, 2.5),    # 상한 안 걸림
    (-1.0, True, -1.0),   # 후진은 그대로
])
def test_speed_limit(speed, active, expected):
    assert speed_limit(speed, active, 1.5) == expected
