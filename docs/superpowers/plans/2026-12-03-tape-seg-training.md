# 테이프 분할 모델 학습 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 팀이 라벨링한 480×228 이미지/마스크 쌍으로 LR-ASPP MobileNetV3 테이프 분할 모델을 Jetson에서 학습하고, ONNX로 내보내고, 평가 세트에서 HSV와 IoU를 비교한다.

**Architecture:** `f1_perception/train_tape_seg.py` 한 파일. 데이터·전처리·지표는 numpy/cv2만 쓰는 함수로 두어 나중에 노드가 torch 없이 `preprocess`를 다시 쓸 수 있게 한다. 학습·변환은 torch/torchvision, 변환 확인은 onnxruntime. `ros2 run f1_perception train_tape_seg`로 실행한다.

**Tech Stack:** Python 3.10, torch 2.8 / torchvision 0.23 (Jetson CUDA), onnxruntime-gpu 1.23, OpenCV, numpy 1.24, pytest.

**Spec:** Claude Doc "테이프 분할 모델 설계" (https://claude.ai/artifact/6LHMf7CuBnjMXbTdvbFRkC), 1차 데이터 문단과 "설계 → 학습", "평가", "테스트" 절. 저장소 초안 `docs/superpowers/specs/2026-12-03-tape-segmentation-design.md`보다 Doc이 최신이다.

**범위 밖 (다음 계획):** 노드 연결(`mask_model`), `race.launch.py` 시뮬 덮어쓰기, 프레임 추출 도구. 노드 연결에는 팀 추출기가 원본 1920×1200에서 480×228을 어떻게 잘랐는지(자른 행)가 필요하다. 이 계획에서는 정보 파일에 `source_crop: null`로 남긴다. Spec 평가 표의 "중앙선을 찾은 비율"과 "`detect_center` 40 ms"도 원본 크기 영상과 자른 행이 있어야 재므로 다음 계획에서 한다.

## Global Constraints

- Jetson: Python 3.10, torch 2.8.0, torchvision 0.23.0, onnxruntime-gpu 1.23.0, numpy 1.24.4. **Jetson에 pip 패키지를 새로 깔지 않는다** (`onnx` 파이썬 패키지도 없다 → `torch.onnx.export(..., dynamo=False)`만 쓴다).
- Python 3.10 문법만 쓴다 (이 PC는 3.13이지만 실행은 Jetson).
- 데이터: `<이름>_image.png`(BGR 3채널, 480×228) + `<이름>_mask.png`(흰색 = 테이프). 학습 `/home/hyu/bags/new_train_masks_153412` 30장, 평가 `/home/hyu/bags/new_val_masks_153613` 20장.
- 모델 입력: RGB, ImageNet 정규화 (mean 0.485/0.456/0.406, std 0.229/0.224/0.225), 1×3×228×480. 출력: 테이프 logit 1×1×228×480, 문턱값 0.5(sigmoid).
- `preprocess`, `read_pair`, `load_pairs`, `dataset_iou`는 torch를 import하지 않는다 (노드가 다시 쓴다).
- 결과물(`best.pt`, `tape_seg.onnx`, `tape_seg.json`, `preview/`)은 `--out` 폴더에 쓰고 **git에 넣지 않는다**. 기본 `~/models/tape_seg_<MMDD>`.
- 주석·docstring·로그는 이 패키지처럼 한국어. 모듈 docstring 맨 위에 사용법 (check_mask.py와 같은 형식).
- 브랜치 `perception/tape-seg-training` (CONTRIBUTING 1장). PR은 김신범이 합친다.

## Review Focus

1. 그림 도구로 고친 마스크가 RGB/RGBA로 저장되거나 가장자리가 회색(안티에일리어싱) → 회색조로 읽고 127 초과를 테이프로 본다 (Task 1 `test_read_pair_rgba_antialiased_mask`).
2. 노트북에서 고쳐 올리다 이름이 바뀐 파일(`..._mask (1).png`), 마스크 빠짐 → 학습 전에 짝 없는 파일 이름을 모두 말하고 멈춘다 (Task 1 `test_load_pairs_reports_unpaired`).
3. 이미지와 마스크 크기가 다르거나, 세트 안에 크기가 다른 장이 섞임 → 파일 이름과 함께 멈춘다 (Task 1 `test_read_pair_size_mismatch`, `test_load_set_mixed_sizes`).
4. 테이프가 없는 평가 프레임 → IoU는 장마다 평균이 아니라 전체 교집합/합집합이라 NaN이 없고, 전부 비면 1.0 (Task 1 `test_dataset_iou_empty_frames`).
5. Jetson에 인터넷이 없어 사전학습 가중치를 못 받음 → 가중치를 둘 폴더(`~/.cache/torch/hub/checkpoints`)를 말하고 멈춘다 (Task 2 `test_build_model_download_failure_message`).

---

### Task 1: 데이터 읽기, 증강, 전처리, IoU

**Files:**
- Create: `perception/f1_perception/f1_perception/train_tape_seg.py`
- Test: `perception/f1_perception/test/test_train_tape_seg.py`

**Interfaces:**
- Produces (모두 `train_tape_seg.py`, torch import 없음):
  - `MEAN = (0.485, 0.456, 0.406)`, `STD = (0.229, 0.224, 0.225)`
  - `load_pairs(folder: str) -> list[tuple[str, str]]` — `(이미지 경로, 마스크 경로)`, 이름순. 짝 없는 파일이 있으면 `ValueError`(짝 없는 이름 전부).
  - `read_pair(image_path: str, mask_path: str) -> tuple[np.ndarray, np.ndarray]` — BGR `uint8` H×W×3, 마스크 `bool` H×W. 못 읽거나 크기가 다르면 `ValueError`(파일 이름 포함).
  - `load_set(folder: str) -> tuple[list[np.ndarray], list[np.ndarray], list[str]]` — 이미지들, 마스크들, 이미지 경로들. 장마다 크기가 다르면 `ValueError`.
  - `augment(image: np.ndarray, mask: np.ndarray, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]` — 같은 모양·dtype.
  - `preprocess(image_bgr: np.ndarray) -> np.ndarray` — `float32` 3×H×W, RGB, MEAN/STD 정규화.
  - `dataset_iou(preds: list[np.ndarray], labels: list[np.ndarray]) -> float`

- [ ] **Step 0: 이 PC에 테스트 환경 만들기 (한 번)**

Run (Git Bash, 저장소 루트):
```bash
python -m venv --system-site-packages "$SCRATCH/venv" && "$SCRATCH/venv/Scripts/pip" install pytest opencv-python-headless pyyaml "torchvision==0.22.1" onnxruntime --index-url https://download.pytorch.org/whl/cpu --extra-index-url https://pypi.org/simple
```
(`$SCRATCH` = 세션 scratchpad. 이 PC의 torch는 2.7.1 CPU라 torchvision 0.22.1을 맞춘다.) Expected: 설치 성공, `python -c "import torch, torchvision, cv2, onnxruntime"` 통과.
테스트 실행은 `cd perception/f1_perception && "$SCRATCH/venv/Scripts/python" -m pytest test/test_train_tape_seg.py -v`.

- [ ] **Step 1: 실패하는 테스트 쓰기**

파일 머리:
```python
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
```

테스트와 단언:
- `test_load_pairs_sorted(tmp_path)`: `b`, `a` 순으로 쓴 뒤 `load_pairs` → 이미지 경로 basename이 `['a_image.png', 'b_image.png']`, 마스크도 같은 순서.
- `test_load_pairs_reports_unpaired(tmp_path)`: `a` 쌍 + `b_image.png`만 + `c_mask (1).png`만 → `pytest.raises(ValueError)`, 메시지에 `'b_image.png'`와 `'c_mask (1).png'`가 모두 있다.
- `test_read_pair_rgba_antialiased_mask(tmp_path)`: 마스크를 4채널로, 테이프 255 / 가장자리 열 200 / 다른 가장자리 열 100으로 저장 → `mask.dtype == bool`, 200 열은 True, 100 열은 False, 이미지 `shape == (228, 480, 3)`.
- `test_read_pair_size_mismatch(tmp_path)`: 마스크만 227×480 → `ValueError`, 메시지에 `'a_mask.png'`.
- `test_load_set_mixed_sizes(tmp_path)`: `a` 228×480, `b` 240×480 → `ValueError`, 메시지에 `'b_image.png'`.
- `test_augment_keeps_shape_and_binary_mask()`: `rng = np.random.default_rng(0)`, 20번 반복 → 이미지 `shape`/`dtype` 그대로(`uint8`), 마스크 `bool`, 마스크 픽셀 수는 원래와 같다 (뒤집기만 하므로).
- `test_augment_flip_moves_mask_and_image_together()`: 테이프가 x=40인 장면, 20번 증강 → 마스크가 뒤집힌 회차가 적어도 한 번 있고, 그때마다 `image[:, 480-52:480-40]`의 평균 B 채널이 바닥(110)보다 50 이상 낮다 (테이프 색이 따라갔다).
- `test_preprocess_rgb_normalized()`: 전부 (B=0, G=0, R=255) 이미지 → `out.shape == (3, 228, 480)`, `out.dtype == np.float32`, `out[0]`(R) ≈ (1 − 0.485)/0.229, `out[2]`(B) ≈ (0 − 0.406)/0.225 (`np.allclose`, atol 1e-5).
- `test_dataset_iou_values()`: 예측 [T,T,F,F] / 정답 [T,F,T,F] 한 장 → 1/3.
- `test_dataset_iou_empty_frames()`: 두 장 — 하나는 예측·정답 모두 빔, 하나는 [T,F]/[T,F] → 1.0. 모두 빈 두 장 → 1.0.

- [ ] **Step 2: 실패 확인**

Run: 위 pytest 명령. Expected: `ImportError`/`AttributeError`로 FAIL.

- [ ] **Step 3: 구현**

`train_tape_seg.py`에 모듈 docstring(사용법: `ros2 run f1_perception train_tape_seg --train <폴더> --val <폴더> [--out <폴더>]`), import는 `argparse, datetime, glob, json, os, subprocess, cv2, numpy`만 (torch는 Task 2 함수 안에서 import).
- `load_pairs`: `glob(*_image.png)`와 `glob(*_mask.png)`의 `<이름>` 집합을 비교. 짝 없는 것 전부를 한 메시지로.
- `read_pair`: 이미지 `IMREAD_COLOR`, 마스크 `IMREAD_GRAYSCALE` 후 `> 127`. RGBA는 `IMREAD_GRAYSCALE`이 알파를 버리고 읽는다.
- `augment`: 사진 변화는 이미지에만 — 밝기 ×U(0.7, 1.3), 대비 U(0.7, 1.3)(평균 중심), 감마 U(0.7, 1.4), HSV H ±3(OpenCV 단위), 확률 0.3으로 3×3 가우시안 흐림, 표준편차 U(0, 5) 잡음. 확률 0.5로 둘 다 좌우 뒤집기. 결과 이미지는 `clip` 후 `uint8`.
- `dataset_iou`: 전체 교집합 합 / 전체 합집합 합, 합집합이 0이면 1.0.

- [ ] **Step 4: 통과 확인**

Run: 같은 pytest. Expected: 10 passed.

- [ ] **Step 5: Commit**

```bash
git switch -c perception/tape-seg-training
git add perception/f1_perception/f1_perception/train_tape_seg.py perception/f1_perception/test/test_train_tape_seg.py
git commit -m "perception: tape segmentation data loading, augmentation, IoU"
```

### Task 2: 모델, 손실, ONNX 변환

**Files:**
- Modify: `perception/f1_perception/f1_perception/train_tape_seg.py`
- Test: `perception/f1_perception/test/test_train_tape_seg.py`

**Interfaces:**
- Consumes: `preprocess` (Task 1).
- Produces:
  - `build_model(pretrained: bool) -> torch.nn.Module` — `lraspp_mobilenet_v3_large(weights=None, weights_backbone=MobileNet_V3_Large_Weights.IMAGENET1K_V1 if pretrained else None, num_classes=1)`. 가중치 내려받기가 실패하면(`OSError`, `urllib.error.URLError`) `SystemExit`, 메시지에 `~/.cache/torch/hub/checkpoints`와 `--no-pretrained`.
  - `loss_fn(logits: torch.Tensor, target: torch.Tensor) -> torch.Tensor` — `BCEWithLogits + (1 − soft Dice)`, 둘 다 N×1×H×W, target float 0/1.
  - `predict(model, images: list[np.ndarray], device: str) -> list[np.ndarray]` — 장마다 `bool` H×W (sigmoid > 0.5), `model.eval()`, `torch.no_grad()`.
  - `export_onnx(model, path: str, height: int, width: int) -> float` — 입력 이름 `image` (1×3×H×W), 출력 이름 `logits` (1×1×H×W), opset 17, `dynamo=False`. `model(x)['out']`만 내는 작은 래퍼로 내보낸다. 내보낸 뒤 onnxruntime `CPUExecutionProvider`로 같은 무작위 입력을 돌려 torch와의 최대 절대 차이를 돌려주고, 1e-3을 넘으면 `RuntimeError`.

- [ ] **Step 1: 실패하는 테스트 쓰기**

이 테스트들 위에 `torch = pytest.importorskip('torch')`, `pytest.importorskip('torchvision')`, `pytest.importorskip('onnxruntime')`.
- `test_build_model_output_shape()`: `build_model(False)`에 0 입력 1×3×228×480 → `model(x)['out'].shape == (1, 1, 228, 480)`.
- `test_build_model_download_failure_message(monkeypatch)`: `t`가 쓰는 `lraspp_mobilenet_v3_large`를 `OSError('no network')`를 던지는 함수로 바꿈 → `build_model(True)`가 `SystemExit`, 메시지에 `checkpoints`와 `--no-pretrained`.
- `test_loss_lower_when_correct()`: target 한가운데 10열 1; 맞는 logits(+8/−8)의 손실 < 반대 logits의 손실, 둘 다 유한.
- `test_predict_returns_bool_masks()`: `build_model(False)`, 228×480 장면 두 장 → 길이 2, 각 `dtype == bool`, `shape == (228, 480)`.
- `test_export_onnx_roundtrip(tmp_path)`: `build_model(False).eval()`, `export_onnx(model, tmp_path/'m.onnx', 228, 480)` → 반환값 < 1e-3, 파일 있음, onnxruntime 세션 입력 이름 `['image']`, 출력 이름 `['logits']`.

- [ ] **Step 2: 실패 확인** — Run: Task 1의 pytest. Expected: 새 5개 FAIL (`AttributeError`).

- [ ] **Step 3: 구현** — 위 Interfaces 그대로. torch/torchvision import는 이 함수들 안에서 (모듈 맨 위 아님). Dice는 배치 전체에서 `1 − (2·Σpt + 1)/(Σp + Σt + 1)`.

- [ ] **Step 4: 통과 확인** — Expected: 15 passed. `onnx` 패키지 없는 venv에서 통과해야 한다 (Jetson과 같은 조건). 실패 메시지가 `onnx` 모듈을 찾으면 Global Constraints 위반이므로 export 방식을 고친다.

- [ ] **Step 5: Commit**

```bash
git add perception/f1_perception/f1_perception/train_tape_seg.py perception/f1_perception/test/test_train_tape_seg.py
git commit -m "perception: LR-ASPP tape model, loss, ONNX export with onnxruntime check"
```

### Task 3: 학습 루프, HSV 비교, 결과물, 명령 등록

**Files:**
- Modify: `perception/f1_perception/f1_perception/train_tape_seg.py`, `perception/f1_perception/setup.py` (`'train_tape_seg = f1_perception.train_tape_seg:main'`), `perception/README.md` (표에 한 줄 + 실행 예), `.gitignore`는 손대지 않는다 (결과물은 저장소 밖)
- Test: `perception/f1_perception/test/test_train_tape_seg.py`

**Interfaces:**
- Consumes: Task 1, 2 전부.
- Produces:
  - `hsv_masks(images: list[np.ndarray], low, high) -> list[np.ndarray]` — `lane_detection_node.yellow_mask`를 **함수 안에서** import해 `> 0`인 bool 마스크.
  - `main(argv=None) -> int` — 인자: `--train DIR`(필수), `--val DIR`(필수), `--out DIR`(기본 `~/models/tape_seg_<MMDD>`), `--epochs 200`, `--batch 8`, `--lr 1e-3`, `--seed 0`, `--config`(HSV 비교용 `lane_detection.yaml`. 없으면 `PARAMS` 기본값, check_mask와 같은 방식), `--no-pretrained`.
  - `--out` 안의 파일: `best.pt`(검증 IoU 최고 state_dict), `tape_seg.onnx`, `tape_seg.json`, `preview/<이름>.png`.
  - `tape_seg.json` 키: `input_width`, `input_height`, `channel_order`(`"RGB"`), `mean`, `std`, `threshold`(0.5), `train_dir`, `val_dir`, `n_train`, `n_val`, `val_iou_model`, `val_iou_hsv`, `hsv_low`, `hsv_high`, `best_epoch`, `epochs`, `date`(ISO), `git_commit`(`git rev-parse --short HEAD`, 실패하면 `null`), `source_crop`(`null`, 다음 계획에서 채움).

동작:
- 장치: CUDA가 되면 `cuda`, 아니면 `cpu`. 시작할 때 장치, 학습·평가 장 수, 이미지 크기를 한 줄씩 출력한다. 학습과 평가 크기가 다르면 `ValueError`.
- 에폭마다 학습 세트를 섞고 `augment` 후 배치. AdamW(lr), 코사인 감쇠. 10 에폭마다 `loss`와 검증 IoU 출력. 검증 IoU가 최고일 때 `best.pt` 저장.
- 끝나면 `best.pt`를 다시 불러 `export_onnx` → 평가 세트 모델 IoU와 HSV IoU 계산 → `tape_seg.json` → `preview/`에 장마다 `원본 | 정답 | 모델 | HSV` 가로 연결(칠한 곳은 자홍 (255, 0, 255), check_mask와 같은 색) → 마지막 줄에 `모델 IoU 0.xxx / HSV IoU 0.xxx` 출력. 0 반환.

- [ ] **Step 1: 실패하는 테스트 쓰기**

`pytest.importorskip('rclpy')`도 건다 (yellow_mask가 ROS 노드 파일에 있다 → Jetson에서만 돈다).
- `test_main_smoke(tmp_path)`: train/val 폴더에 `scene()` 4쌍씩 (테이프 x를 다르게), `t.main(['--train', tr, '--val', va, '--out', out, '--epochs', '2', '--batch', '2', '--no-pretrained'])` → 반환 0, `best.pt`·`tape_seg.onnx`·`tape_seg.json` 있음, json의 `n_train == 4`, `input_width == 480`, `input_height == 228`, `source_crop is None`, `0 <= val_iou_model <= 1`, `0 <= val_iou_hsv <= 1`, `preview/` 안 png 4개.

- [ ] **Step 2: 실패 확인 (Jetson)** — 아래 Task 4 Step 1의 명령. Expected: `test_main_smoke` FAIL.
  이 PC에서는 rclpy가 없어 SKIP이 정상이다. 앞 15개는 이 PC에서 계속 PASS여야 한다.

- [ ] **Step 3: 구현** — 위 Interfaces와 동작 그대로. `setup.py` console_scripts에 한 줄. `perception/README.md` 도구 표에 `train_tape_seg` 한 줄과 실행 예.

- [ ] **Step 4: 통과 확인** — 이 PC: 15 passed, 1 skipped. Jetson: Task 4 Step 1.

- [ ] **Step 5: Commit**

```bash
git add perception/f1_perception/f1_perception/train_tape_seg.py perception/f1_perception/test/test_train_tape_seg.py perception/f1_perception/setup.py perception/README.md
git commit -m "perception: train_tape_seg training loop, HSV comparison, outputs"
```

### Task 4: Jetson에서 테스트와 실제 학습 (사람이 실행)

Jetson 명령은 사용자가 SSH 창에서 돌리고 결과를 붙인다. 브랜치는 사용자 허락을 받고 push한다.

- [ ] **Step 1: Jetson 테스트**

```bash
cd ~/wall_follow && cd src/f1tenth_wall_gap_follow && git fetch && git switch perception/tape-seg-training && cd ~/wall_follow && colcon build --packages-select f1_perception && source install/setup.bash && colcon test --packages-select f1_perception && colcon test-result --verbose
```
(저장소 위치가 다르면 그 경로로. calibration.md는 `~/wall_follow/src/f1tenth_wall_gap_follow`를 쓴다.) Expected: 실패 0, `test_main_smoke` 통과.

- [ ] **Step 2: 실제 학습**

먼저 비교 기준 HSV를 맞춘다 (Spec 평가 절): 학습 폴더의 `*_image.png` 몇 장으로 `ros2 run f1_perception check_mask <이미지들> --config <lane_detection.yaml>`을 돌리며 `hsv_low`/`hsv_high`를 고친다. 평가 폴더 이미지는 쓰지 않는다. 그다음 주행 노드를 끈 상태에서:
```bash
ros2 run f1_perception train_tape_seg --train /home/hyu/bags/new_train_masks_153412 --val /home/hyu/bags/new_val_masks_153613 --config ~/wall_follow/src/f1tenth_wall_gap_follow/perception/f1_perception/config/lane_detection.yaml
```
Expected: 첫 줄에 `cuda`. 마지막 줄 `모델 IoU … / HSV IoU …`. `~/models/tape_seg_1203/`에 결과물 4가지.

- [ ] **Step 3: 결과 기록**

`preview/` 몇 장을 눈으로 보고 (반사·박스·다리에서 모델이 칠하는지), 두 IoU와 `best_epoch`를 Doc의 "평가" 절 아래와 PR 설명 "확인한 것"에 적는다. 같은 날 찍은 평가 세트라 점수가 실제보다 좋게 나올 수 있다는 점도 같이 적는다.
