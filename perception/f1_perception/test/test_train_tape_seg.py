"""테이프 분할 학습 도구 (train_tape_seg)의 계산 확인. torch 없는 것부터."""
import json
import os
import sys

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


# ---------------------------------------------------------------- 모델 (torch가 있는 곳에서만)

def need_torch():
    pytest.importorskip('torchvision')
    pytest.importorskip('onnxruntime')
    return pytest.importorskip('torch')


def test_build_model_output_shape():
    torch = need_torch()
    model = t.build_model(False).eval()
    with torch.no_grad():
        out = model(torch.zeros(1, 3, 228, 480))['out']
    assert tuple(out.shape) == (1, 1, 228, 480)


def test_build_model_fast_batchnorm_stats():
    # MobileNetV3 기본 momentum 0.01이면 짧은 학습에서 평가 모드 통계가 안 따라와 평가 IoU가 0이었다 (12-03)
    torch = need_torch()
    momenta = {m.momentum for m in t.build_model(False).modules() if isinstance(m, torch.nn.BatchNorm2d)}
    assert momenta == {0.1}


def test_build_model_download_failure_message(monkeypatch):
    need_torch()
    import torchvision.models.segmentation as seg

    def offline(**kwargs):
        raise OSError('no network')

    monkeypatch.setattr(seg, 'lraspp_mobilenet_v3_large', offline)
    with pytest.raises(SystemExit) as err:
        t.build_model(True)
    assert 'checkpoints' in str(err.value)
    assert '--no-pretrained' in str(err.value)


def test_loss_lower_when_correct():
    torch = need_torch()
    target = torch.zeros(1, 1, 8, 20)
    target[..., 5:15] = 1
    good = torch.where(target > 0, 8.0, -8.0)
    loss_good, loss_bad = t.loss_fn(good, target), t.loss_fn(-good, target)
    assert torch.isfinite(loss_good) and torch.isfinite(loss_bad)
    assert loss_good < loss_bad


def test_predict_returns_bool_masks():
    need_torch()
    model = t.build_model(False)
    out = t.predict(model, [scene()[0], scene(x=100)[0]], 'cpu')
    assert len(out) == 2
    assert all(m.dtype == bool and m.shape == (228, 480) for m in out)


def test_export_onnx_roundtrip(tmp_path):
    need_torch()
    pytest.importorskip('onnx')     # torch.onnx.export가 쓴다 (Jetson에는 따로 깐다)
    import onnxruntime as ort
    model = t.build_model(False).eval()
    path = str(tmp_path / 'm.onnx')
    diff = t.export_onnx(model, path, 228, 480)
    assert diff < 1e-3
    session = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
    assert [i.name for i in session.get_inputs()] == ['image']
    assert [o.name for o in session.get_outputs()] == ['logits']


# ---------------------------------------------------------------- 전체 실행

def test_main_fails_fast_without_onnx(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, 'onnx', None)      # import onnx가 실패하게
    out = tmp_path / 'out'
    with pytest.raises(SystemExit) as err:
        t.main(['--train', str(tmp_path), '--val', str(tmp_path), '--out', str(out)])
    assert 'onnx' in str(err.value)
    assert not out.exists()                             # 학습 전에 멈췄다


def test_main_bad_config_fails_before_training(tmp_path):
    need_torch()
    pytest.importorskip('onnx')
    data = tmp_path / 'data'
    data.mkdir()
    write_pair(data, 'a', *scene())
    out = tmp_path / 'out'
    with pytest.raises(FileNotFoundError):
        t.main(['--train', str(data), '--val', str(data), '--out', str(out), '--epochs', '1',
                '--no-pretrained', '--config', str(tmp_path / 'typo.yaml')])
    assert not out.exists()         # 200 에폭을 버리기 전에 멈췄다


def test_load_set_rejects_masks_without_tape(tmp_path):
    # 0/1로 저장했거나 자홍색으로 칠한 마스크는 전부 바닥으로 읽힌다 → '아무것도 없음'을 배워 HSV를 거짓으로 이긴다
    image, mask = scene()
    write_pair(tmp_path, 'a', image, (mask > 0).astype(np.uint8))   # 0/1
    with pytest.raises(ValueError) as err:
        t.load_set(str(tmp_path))
    assert '흰색' in str(err.value)


def test_main_smoke(tmp_path):
    need_torch()
    pytest.importorskip('onnx')
    pytest.importorskip('rclpy')    # HSV 비교의 yellow_mask가 ROS 노드 파일에 있다 (Jetson에서만 돈다)
    train, val, out = tmp_path / 'train', tmp_path / 'val', tmp_path / 'out'
    train.mkdir()
    val.mkdir()
    for k, x in enumerate((60, 150, 260, 380)):
        write_pair(train, f'f{k}', *scene(x=x))
        write_pair(val, f'f{k}', *scene(x=x + 20))
    assert t.main(['--train', str(train), '--val', str(val), '--out', str(out),
                   '--epochs', '2', '--batch', '2', '--no-pretrained']) == 0
    for name in ('best.pt', 'tape_seg.onnx', 'tape_seg.json'):
        assert (out / name).exists()
    info = json.loads((out / 'tape_seg.json').read_text(encoding='utf-8'))
    assert info['n_train'] == 4
    assert (info['input_width'], info['input_height']) == (480, 228)
    assert info['source_crop'] is None
    assert 0 <= info['val_iou_model'] <= 1 and 0 <= info['val_iou_hsv'] <= 1
    assert len(os.listdir(out / 'preview')) == 4
