"""테이프 분할 학습 도구 (train_tape_seg)의 계산 확인. torch 없는 것부터."""
import os

import cv2
import numpy as np
import pytest

from f1_perception import train_tape_seg as t


def write_pair(folder, name, image, mask):
    cv2.imwrite(os.path.join(folder, f'{name}_image.png'), image)
    cv2.imwrite(os.path.join(folder, f'{name}_mask.png'), mask)


def scene(h=228, w=480, x=200):
    """회색 바닥에 세로 노란 테이프 한 줄."""
    image = np.full((h, w, 3), 110, np.uint8)
    image[:, x:x + 12] = (20, 215, 240)
    mask = np.zeros((h, w), np.uint8)
    mask[:, x:x + 12] = 255
    return image, mask


# ---------------------------------------------------------------- 데이터

def test_load_pairs_sorted(tmp_path):
    write_pair(tmp_path, 'b', *scene())
    write_pair(tmp_path, 'a', *scene())
    pairs = t.load_pairs(str(tmp_path))
    assert [os.path.basename(i) for i, _ in pairs] == ['a_image.png', 'b_image.png']
    assert [os.path.basename(m) for _, m in pairs] == ['a_mask.png', 'b_mask.png']


def test_load_pairs_reports_unpaired(tmp_path):
    image, mask = scene()
    write_pair(tmp_path, 'a', image, mask)
    cv2.imwrite(str(tmp_path / 'b_image.png'), image)
    cv2.imwrite(str(tmp_path / 'c_mask (1).png'), mask)
    with pytest.raises(ValueError) as err:
        t.load_pairs(str(tmp_path))
    assert 'b_image.png' in str(err.value)
    assert 'c_mask (1).png' in str(err.value)


def test_read_pair_rgba_antialiased_mask(tmp_path):
    image, _ = scene()
    mask = np.zeros((228, 480, 4), np.uint8)
    mask[..., 3] = 255
    mask[:, 200:212, :3] = 255
    mask[:, 212, :3] = 200          # 그림 도구 가장자리: 밝은 회색은 테이프
    mask[:, 199, :3] = 100          # 어두운 회색은 바닥
    cv2.imwrite(str(tmp_path / 'a_image.png'), image)
    cv2.imwrite(str(tmp_path / 'a_mask.png'), mask)
    img, m = t.read_pair(str(tmp_path / 'a_image.png'), str(tmp_path / 'a_mask.png'))
    assert img.shape == (228, 480, 3)
    assert m.dtype == bool
    assert m[:, 212].all()
    assert not m[:, 199].any()


def test_read_pair_size_mismatch(tmp_path):
    image, mask = scene()
    write_pair(tmp_path, 'a', image, mask[:227])
    with pytest.raises(ValueError) as err:
        t.read_pair(str(tmp_path / 'a_image.png'), str(tmp_path / 'a_mask.png'))
    assert 'a_mask.png' in str(err.value)


def test_load_set_mixed_sizes(tmp_path):
    write_pair(tmp_path, 'a', *scene())
    write_pair(tmp_path, 'b', *scene(h=240))
    with pytest.raises(ValueError) as err:
        t.load_set(str(tmp_path))
    assert 'b_image.png' in str(err.value)


# ---------------------------------------------------------------- 증강

def test_augment_keeps_shape_and_binary_mask():
    image, mask = scene()
    mask = mask > 0
    rng = np.random.default_rng(0)
    for _ in range(20):
        img, m = t.augment(image, mask, rng)
        assert img.shape == image.shape and img.dtype == np.uint8
        assert m.dtype == bool and m.shape == mask.shape
        assert m.sum() == mask.sum()


def test_augment_flip_moves_mask_and_image_together():
    image, mask = scene(x=40)
    mask = mask > 0
    rng = np.random.default_rng(1)
    flipped = 0
    for _ in range(20):
        img, m = t.augment(image, mask, rng)
        if m[:, 430].all():
            flipped += 1
            tape_b = img[:, 428:440, 0].mean()
            floor_b = img[:, 200:300, 0].mean()
            assert floor_b - tape_b >= 25   # 안 따라갔으면 이 열도 바닥이라 차이가 0 근처
        else:
            assert m[:, 45].all()
    assert flipped >= 1


# ---------------------------------------------------------------- 전처리, 지표

def test_preprocess_rgb_normalized():
    image = np.zeros((228, 480, 3), np.uint8)
    image[..., 2] = 255             # BGR의 R
    out = t.preprocess(image)
    assert out.shape == (3, 228, 480)
    assert out.dtype == np.float32
    assert np.allclose(out[0], (1 - 0.485) / 0.229, atol=1e-5)
    assert np.allclose(out[2], (0 - 0.406) / 0.225, atol=1e-5)


def test_dataset_iou_values():
    pred = np.array([True, True, False, False])
    label = np.array([True, False, True, False])
    assert t.dataset_iou([pred], [label]) == pytest.approx(1 / 3)


def test_dataset_iou_empty_frames():
    empty = np.zeros(2, bool)
    one = np.array([True, False])
    assert t.dataset_iou([empty, one], [empty, one]) == 1.0
    assert t.dataset_iou([empty, empty], [empty, empty]) == 1.0
