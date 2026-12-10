"""Gap 선택이 장애물 앞에서 좌우로 뒤집히지 않는지 확인한다 (find_max_gap의 직전 구간 유지)."""

import importlib.util
import os

import numpy as np
import pytest
import rclpy

spec = importlib.util.spec_from_file_location(
    'reactive_node', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'reactive_node.py'))
rn = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rn)


@pytest.fixture(scope='module')
def node():
    rclpy.init()
    n = rn.ReactiveFollowGap()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def free(*runs, size=400):
    """(시작 빔, 끝 빔, 깊이 m) 구간들만 열린 화면. 나머지는 0(막힘)."""
    f = np.zeros(size)
    for start, end, depth in runs:
        f[start:end] = depth
    return f


def test_keeps_side_when_it_shrank_past_the_previous_target(node):
    # bag 2026-12-03 23:36:25.85: 왼쪽 길이 줄어 직전 목표가 경계 바로 밖이 됐고 오른쪽 길이 더 깊었다.
    # 같은 길로 보지 않아 오른쪽으로 뒤집혔다가 다음 스캔에 되돌아왔다 (우물쭈물)
    node.previous_best_index = 250
    assert node.find_max_gap(free((100, 160, 2.46), (170, 240, 0.89))) == (170, 240)


def test_far_away_gap_is_not_held(node):
    node.previous_best_index = 390
    assert node.find_max_gap(free((100, 160, 2.46), (170, 240, 0.89))) == (100, 160)


def test_target_stays_on_the_side_of_the_gap_it_was_on(node):
    # 같은 bag 25.85: 길은 유지했는데 길이 얕아지며 가장 깊은 빔이 길의 반대쪽 끝으로 옮겨 가 목표가 23° 튀었다.
    # 깊이가 같은 묶음이 여럿이면 직전 목표에 가까운 묶음을 고른다 (긴 묶음보다 우선)
    gap = np.full(100, 0.8)
    gap[5:25] = 0.9           # 왼쪽 끝 (더 긴 묶음)
    gap[80:90] = 0.9          # 오른쪽 끝 = 직전 목표 쪽
    node.previous_best_index = 200 + 88
    assert 280 <= node.find_best_point(200, 300, np.concatenate([np.zeros(200), gap, np.zeros(100)])) < 290
    node.previous_best_index = None
    assert 205 <= node.find_best_point(200, 300, np.concatenate([np.zeros(200), gap, np.zeros(100)])) < 225


def test_much_deeper_gap_still_wins(node):
    # 붙잡은 길이 막혀 가면(다른 길보다 가산점 넘게 얕으면) 바꾼다
    node.previous_best_index = 200
    assert node.find_max_gap(free((100, 160, 3.5), (170, 240, 0.89))) == (100, 160)


def test_reachable_much_deeper_gap_drops_hold(node):
    # 2026-12-10 생수병 코너: 붙잡은 바깥 Gap 1.60 m(막다른 벽), 안쪽 3.07 m이고 그쪽 호가 비어 있으면 바꾼다
    node.previous_best_index = 200
    f = free((100, 160, 3.07), (170, 240, 1.60))
    assert node.find_max_gap(f) == (170, 240)
    assert node.find_max_gap(f, reach=lambda s, e: 1.29) == (100, 160)


def test_unreachable_deeper_gap_keeps_hold(node):
    # 12-03 뒤집힘 값: 반대편으로 가는 호가 막혀 있으면(장애물을 가로질러야 하면) 그대로 붙잡는다
    node.previous_best_index = 250
    f = free((100, 160, 2.46), (170, 240, 0.89))
    assert node.find_max_gap(f, reach=lambda s, e: 0.4) == (170, 240)
