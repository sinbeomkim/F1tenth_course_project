"""차선 양옆을 맵 이미지에 칠하는 과정을 확인한다."""

import cv2
import numpy as np
import yaml

from f1_localization.tape_mapping_node import TapeGrid, lane_edges, to_map


def make_map(tmp_path):
    cv2.imwrite(str(tmp_path / 'track.pgm'), np.full((100, 200), 254, np.uint8))   # 0.05 m/칸, 10 m x 5 m
    meta = {'image': 'track.pgm', 'resolution': 0.05, 'origin': [-2.0, -1.0, 0.0],
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}
    (tmp_path / 'track.yaml').write_text(yaml.safe_dump(meta))
    return tmp_path / 'track.yaml'


def test_to_map_rotates_and_translates():
    assert np.allclose(to_map(np.array([[1.0, 0.0], [0.0, 1.0]]), 2.0, 3.0, np.pi / 2), [[2.0, 4.0], [1.0, 3.0]])


def test_lane_edges():
    edges = lane_edges(np.array([[1.0, 0.1]]), 0.9)
    assert np.allclose(edges, [[1.0, 0.55], [1.0, -0.35]])


def test_paint_and_save(tmp_path):
    grid = TapeGrid(str(make_map(tmp_path)))
    # 칸(0.05 m) 중앙에 찍어 경계 반올림을 피한다: x 0~2 m의 40칸, y = 0.525 m
    line = np.stack([np.arange(40) * 0.05 + 0.025, np.full(40, 0.525)], axis=1)
    for _ in range(3):
        grid.add(line)
    grid.add(np.array([[3.025, -0.475]]))                  # 한 번만 찍힌 잡티
    assert grid.add(np.array([[100.0, 100.0]])) == 0       # 맵 밖

    cells = grid.save(str(tmp_path / 'out' / 'track_tape'), min_hits=3, thickness_px=1)
    image = cv2.imread(str(tmp_path / 'out' / 'track_tape.pgm'), cv2.IMREAD_GRAYSCALE)
    meta = yaml.safe_load((tmp_path / 'out' / 'track_tape.yaml').read_text())
    assert cells == 40
    assert image[99 - int(1.525 / 0.05), int(3.025 / 0.05)] == 0       # 선 위는 벽(검정)
    assert image[99 - int(0.525 / 0.05), int(5.025 / 0.05)] == 254     # min_hits 미만 잡티는 안 칠한다
    assert meta['image'] == 'track_tape.pgm' and meta['origin'] == [-2.0, -1.0, 0.0]
