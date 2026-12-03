# perception — 인지

카메라 영상에서 바닥의 노란 테이프 차선을 찾아 차선 중앙선을 낸다.

| 패키지 | 노드 / 도구 | 하는 일 |
| --- | --- | --- |
| `f1_perception` | `lane_detection_node` | 영상 → 노란색 마스크(HSV) → 바닥 좌표 → 좌/우 선 → 중앙선 |
| | `check_mask` | 사진 파일로 노란색 범위 확인 (ROS 노드 아님) |
| | `train_tape_seg` | 테이프 분할 모델(LR-ASPP MobileNetV3) 학습 → ONNX, 평가 세트에서 HSV와 IoU 비교. Jetson에서 돈다 (ROS 노드 아님) |
| | `sim_camera_node` | **시뮬 전용** 가상 카메라. 시뮬 차 위치에서 찍힐 바닥 영상을 바닥 그림으로 계산해 같은 토픽으로 낸다 (README 5장 시뮬레이터). 덕트(둥근 관)와 박스는 세워서 덧그린다. 지연·픽셀 잡음은 `config/sim_camera.yaml` (0이면 끔) |

**입력** `/flir_camera/image_raw` (sensor_msgs/Image, `bayer_rggb8`, 1920×1200, 약 37 fps)
**출력** `/perception/lane_center` (nav_msgs/Path, frame `base_link`, 차선을 찾았을 때만)

**카메라**: FLIR Blackfly S (BFS-U3-23S3). 드라이버는 따로 띄운다 (수업 IRCV 3주차와 같은 명령):

```bash
ros2 launch spinnaker_camera_driver driver_node.launch.py camera_type:=blackfly_s serial:="'<카메라 시리얼>'"
ros2 topic hz /flir_camera/image_raw        # 영상이 나오는지
```

- `bayer_rggb8`은 `cv_bridge`의 `bgr8` 변환으로 색이 맞게 나온다 (2026-11-19 확인: 노란색 → HSV H 26).
  OpenCV로 직접 바꿀 때는 ROS `rggb8` = OpenCV `COLOR_BayerBG2BGR`이다. `RG`를 쓰면 노란 테이프가 하늘색이 된다.
- 설정: `f1_perception/config/lane_detection.yaml`. **바닥 보정값(`calib_pixels`, `calib_ground`)을 채워야 노드가 뜬다** ([docs/calibration.md](../docs/calibration.md) 2장).
  HSV(18,50,120)~(36,255,255)와 차선 폭 0.80 m는 수업 트랙 값이다. 시연장에서 다시 맞춘다.
- 내부값: `f1_perception/config/camera_info.yaml` (수업 카메라 `ost.yaml`. 우리 카메라로 다시 보정해 덮어쓴다).
- 바닥 좌표 변환은 지금 호모그래피다. 팀 방식은 **카메라 내부값 + extrinsic**이고, 바꾸는 일이 남아 있다 (같은 문서 2장, README 8장).
  extrinsic은 `bringup/f1_bringup/config/vehicle.yaml`에서 받는다.
- 혼자 띄우기: `ros2 run f1_perception lane_detection_node --ros-args --params-file <설정 yaml>`
- 노란색 범위 확인: `ros2 run f1_perception check_mask 사진.jpg --config <설정 yaml>` → `사진_mask.png`
- 테이프 모델 학습 (Jetson, 주행 노드는 끈다):
  `ros2 run f1_perception train_tape_seg --train <학습 폴더> --val <평가 폴더> --config <설정 yaml>`
  - 폴더에는 `<이름>_image.png` + `<이름>_mask.png`(흰색 = 테이프) 짝, 모두 같은 크기. 결과는 `~/models/tape_seg_<MMDD>/`
    (`best.pt`, `tape_seg.onnx`, `tape_seg.json`, `preview/` = 원본 | 정답 | 모델 | HSV). **git에 넣지 않는다.**
  - 처음 한 번 `onnx` 패키지가 필요하다 (ONNX 내보내기가 쓴다): `pip3 install --dry-run onnx`로 torch·numpy가 안 바뀌는지
    본 뒤 `pip3 install onnx`. 없으면 학습 전에 멈춘다.
  - 가장 좋은 에폭은 평가 세트 IoU로 고른다 (1차 데이터에 따로 뗄 검증 세트가 없다). 그래서 평가 점수가 실제보다 좋게 나올 수 있다.
  - 비교 기준 HSV는 `--config`의 값이다. 먼저 학습 폴더 이미지로 `check_mask`를 돌려 맞춘다 (평가 폴더 이미지는 쓰지 않는다).
  - 설계: Claude Doc "테이프 분할 모델 설계".
- 테스트: `colcon test --packages-select f1_perception` (가짜 카메라 화면으로 직선, 커브, 한쪽 선만 보일 때를 확인)
- YOLO 등으로 바꿀 때는 `yellow_mask` 함수만 바꾼다. 뒤 단계는 마스크(0/255 이미지)만 받는다.
