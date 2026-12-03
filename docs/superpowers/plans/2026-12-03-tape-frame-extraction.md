# 테이프 학습 프레임 추출 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 카메라 bag에서 서로 다른 장면만 골라 `train_tape_seg`가 읽는 `<이름>_image.png` + `<이름>_mask.png`(HSV 초벌) 쌍과 검수용 미리보기를 만들고, 자른 영역을 `crop.json`에 남긴다.

**Architecture:** `f1_perception/extract_tape_frames.py` 한 파일. 자르기·간격·중복 건너뛰기는 numpy/cv2 함수(이 PC에서 테스트), bag 읽기는 `rosbag2_py` + `cv_bridge`(노드와 같은 `bgr8` 변환, Jetson에서 테스트). `train_tape_seg`는 학습 폴더의 `crop.json`을 정보 파일 `source_crop`에 옮긴다.

**Tech Stack:** Python 3.10, ROS 2 Humble `rosbag2_py`, `cv_bridge`, OpenCV, numpy, pytest.

**Spec:** Claude Doc "테이프 분할 모델 설계" 6.2(프레임 추출과 초벌 라벨), 6.3(검수). 12-03 1차 결과: 팀 추출본은 같은 장면이 10장 이상 반복되고 정답이 HSV 그대로라 비교가 안 됐다 (ledger `.superpowers/sdd/2026-12-03-tape-seg-training/progress.md`).

## Global Constraints

- 자르기: 원본 1920×1200의 **352~912행** 전체 폭, **1/4로 줄여 480×140** (`cv2.INTER_AREA`). 352행 ≈ 앞 3 m, 906행 ≈ 범퍼 위 0.57 m, 442행 ≈ 1.6 m (lane_detection.yaml 호모그래피로 계산, 12-03).
- 영상 변환은 노드와 같게 `CvBridge().imgmsg_to_cv2(msg, 'bgr8')`.
- 초벌 마스크는 기존 `yellow_mask`(줄인 영상에 적용) + `--config`의 HSV, 0/255.
- 파일 이름 `<bag 이름>_<NNNN>_image.png` / `_mask.png`, 미리보기 `preview/<bag 이름>_<NNNN>.png` (원본 | 초벌 칠함, 자홍 (255, 0, 255)).
- **사람이 고친 마스크를 덮어쓰지 않는다**: `--out`에 `*_mask.png`가 하나라도 있으면 아무것도 쓰지 않고 멈춘다.
- Jetson 시스템 `python3`(ROS)로 돈다. 새 패키지 없음. torch를 import하지 않는다.
- 브랜치 `perception/tape-seg-training`에 이어서 커밋한다. 커밋 작성자 `aliciacho <aliciacho@hanyang.ac.kr>` (`git -c`).

## Review Focus

1. 이미 검수한 폴더에 다시 추출 → 덮어쓰지 않고 멈춘다 (Task 2 `test_main_refuses_existing_masks`).
2. 녹화가 비정상 종료되어 `metadata.yaml`이 없는 bag → `ros2 bag reindex`를 안내하고 멈춘다 (Task 2 `test_bag_without_metadata`, rosbag2 없이 돈다).
3. 토픽 이름이 다른 bag → 그 bag에 있는 토픽들을 말하고 멈춘다 (Task 2 `test_main_from_tiny_bag`의 잘못된 토픽 부분, Jetson).
4. 차가 서 있는 구간 → 같은 장면은 한 장만 (Task 1 `test_sampler_skips_still_frames`).
5. 해상도가 다른 옛 bag(1280×720) → 크기를 말하고 멈춘다 (Task 1 `test_crop_resize_wrong_size`).

---

### Task 1: 자르기, 간격·중복 고르기

**Files:**
- Create: `perception/f1_perception/f1_perception/extract_tape_frames.py`
- Test: `perception/f1_perception/test/test_extract_tape_frames.py`

**Interfaces:**
- Produces:
  - `CROP_ROWS = (352, 912)`, `SCALE = 0.25`, `SOURCE_SIZE = (1920, 1200)`
  - `crop_resize(bgr: np.ndarray) -> np.ndarray` — 1200×1920×3 → 140×480×3. 크기가 다르면 `ValueError`(받은 크기와 1920x1200을 말함).
  - `class Sampler(every_s: float, min_diff: float)` + `take(t_ns: int, small: np.ndarray) -> bool` — 마지막으로 고른 장보다 `every_s` 이상 지났고, 회색조 `small`의 평균 절대 차이가 `min_diff`(0~255) 이상일 때만 True. 첫 장은 True.
  - `small_gray(bgr: np.ndarray) -> np.ndarray` — 120 폭으로 줄인 회색조 float32 (중복 비교용).

- [ ] **Step 1: 실패하는 테스트**
  - `test_crop_resize_shape`: 0으로 찬 1200×1920×3 → `shape == (140, 480, 3)`, `dtype == uint8`. 행 352만 255인 원본 → 결과 첫 행 평균 > 0, 행 351만 255 → 결과 전부 0.
  - `test_crop_resize_wrong_size`: 720×1280×3 → `ValueError`, 메시지에 `1280x720`과 `1920x1200`.
  - `test_sampler_spacing`: 매 장 다른 무작위 `small`(고정 시드), 20 Hz로 3초(60장), `Sampler(0.5, 3.0)` → 고른 개수 6 (0, 0.5, …, 2.5 s).
  - `test_sampler_skips_still_frames`: 같은 `small` 60장, 20 Hz → 고른 개수 1.
- [ ] **Step 2: 실패 확인** — `cd perception/f1_perception && "$SCRATCH/venv/Scripts/python" -m pytest test/test_extract_tape_frames.py -q` → ImportError.
- [ ] **Step 3: 구현** — 모듈 docstring(사용법·검수 순서), import는 `argparse, json, os, sys, cv2, numpy`만.
- [ ] **Step 4: 통과 확인** — 4 passed.
- [ ] **Step 5: 커밋** — `perception: extract_tape_frames crop and sampler`.

### Task 2: bag 읽기, 파일 쓰기, crop.json, 학습 쪽 연결

**Files:**
- Modify: `extract_tape_frames.py`, `perception/f1_perception/f1_perception/train_tape_seg.py`, `perception/f1_perception/setup.py` (`'extract_tape_frames = f1_perception.extract_tape_frames:main'`), `perception/README.md`
- Test: `test_extract_tape_frames.py`, `test_train_tape_seg.py`

**Interfaces:**
- Consumes: Task 1 전부, `lane_detection_node.yellow_mask`·`PARAMS` (함수 안에서 import).
- Produces:
  - `read_images(bag_dir: str, topic: str)` — `(t_ns, bgr)` 생성기. 먼저 `<bag_dir>/metadata.yaml`이 없으면 `SystemExit`(메시지에 `ros2 bag reindex`). 저장 형식은 그 파일의 `storage_identifier`. 토픽이 없으면 `SystemExit`(있는 토픽 목록).
  - `main(argv=None) -> int` — 인자: `bags`(1개 이상), `--out`(필수), `--topic`(기본 `/flir_camera/image_raw`), `--every 0.5`, `--min-diff 3.0`, `--config`. 쓰기 전에 `--out`의 `*_mask.png`를 검사한다. 끝에 `crop.json`과 bag마다 고른 장 수를 출력.
  - `crop.json` 키: `rows` [352, 912], `scale` 0.25, `size` [480, 140], `source_size` [1920, 1200], `topic`, `bags`(이름 목록), `every_s`, `min_diff`, `hsv_low`, `hsv_high`.
  - `train_tape_seg.source_crop(folder: str)` — `<folder>/crop.json`이 있으면 그 dict, 없으면 None. `main`의 정보 파일 `source_crop`이 이것을 쓴다.

- [ ] **Step 1: 실패하는 테스트**
  - `test_bag_without_metadata(tmp_path)`: 빈 폴더 → `SystemExit`, 메시지에 `reindex` (rosbag2 없이).
  - `test_main_refuses_existing_masks(tmp_path)`: `--out`에 `x_mask.png` 하나 → `SystemExit`, 폴더 파일 목록 그대로 (rosbag2 없이: 검사가 bag 열기보다 먼저).
  - `test_source_crop(tmp_path)` (test_train_tape_seg): crop.json 없음 → None, `{"rows": [352, 912]}` 씀 → 같은 dict.
  - `test_main_from_tiny_bag(tmp_path)` (`importorskip('rosbag2_py')`, `importorskip('cv_bridge')`): `SequentialWriter`(sqlite3)로 `bgr8` 1200×1920 10장을 0.1 s 간격으로 쓰고(장마다 노란 세로 띠 위치를 바꿈) `main([bag, '--out', out, '--every', '0.25'])` → 반환 0, `*_image.png` 4장(0, 0.3, 0.6, 0.9 s), 각 `(140, 480, 3)`, 마스크 값 ⊂ {0, 255}이고 0이 아닌 픽셀이 있음, `preview/` png 4장, `crop.json`의 `size == [480, 140]`. 같은 bag에 `--topic /nope`과 새 `--out` → `SystemExit`, 메시지에 `/flir_camera/image_raw`.
- [ ] **Step 2: 실패 확인** — 이 PC: 앞 3개 FAIL, tiny bag은 SKIP.
- [ ] **Step 3: 구현** — 위 Interfaces 그대로. README perception 도구 표에 한 줄, 사용법(추출 → 미리보기로 검수 → 마스크 고치기 → 학습)과 "평가 세트는 학습과 다른 bag에서" 한 줄.
- [ ] **Step 4: 통과 확인** — 이 PC: extract 6 passed 1 skipped, train 21 passed 1 skipped. Jetson은 Task 3.
- [ ] **Step 5: 커밋** — `perception: extract_tape_frames from bags, crop.json into training info`.

### Task 3: Jetson에서 추출 (사람이 실행)

- [ ] `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest test/test_extract_tape_frames.py -q` (ROS source 후, `~/tape-seg/perception/f1_perception`) → 실패 0, tiny bag 통과.
- [ ] 학습: `python3 -m f1_perception.extract_tape_frames --out ~/tape_data/train_1203 ~/bags/lane_1203_153107_new_train ~/bags/lane_1203_153412_new_train --config config/lane_detection.yaml`
- [ ] 평가: 학습에 안 쓴 bag 하나로 `--out ~/tape_data/val_1203`.
- [ ] 장 수가 학습 150장보다 적으면 `--every`를 줄이거나 11-29 bag을 더한다.
- [ ] 미리보기를 보고 틀린 마스크를 고친다 (평가 세트는 전부 사람이 본다). 그다음 `train_tape_seg --train ~/tape_data/train_1203 --val ~/tape_data/val_1203`.
