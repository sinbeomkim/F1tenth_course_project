# perception — 인지

카메라 영상에서 바닥의 노란 테이프 차선을 찾아 차선 중앙선 발행. 창의·도전에서는 그 차선 안의 LiDAR 점을
장애물로 보고 회피용 중앙선도 발행.

| 패키지 | 노드 / 도구 | 하는 일 |
| --- | --- | --- |
| `f1_perception` | `lane_detection_node` | 영상 → 테이프 마스크(학습 모델 또는 HSV) → 바닥 좌표 → 좌/우 선 → 중앙선 |
| | `lane_obstacle_node` | **창의·도전 전용**. 카메라 차선 안 LiDAR 점 = 장애물 → 회피 중앙선 `/perception/lane_center_avoid`, 장애물 거리 `/perception/lane_obstacle_m`, `/perception/path_blocked_m`, 확인 영상 `/perception/obstacle_image` |
| | `check_mask` | 사진 파일로 노란색 범위 확인 (ROS 노드 아님) |
| | `train_tape`, `export_labels` | 테이프 색 학습 모델(MLP → 표, `config/tape_mlp.npz`): bag 영상 + HSV 자동 라벨로 학습, 라벨 수정용 PNG 내보내기 ([docs/rosbag_camera.md](../docs/rosbag_camera.md)) |
| | `sim_camera_node` | **시뮬 전용** 가상 카메라. 시뮬 차 위치에서 찍힐 바닥 영상을 바닥 그림으로 계산해 같은 토픽으로 발행 (메인 README 4.3). 덕트(둥근 관)와 박스는 세워서 덧그림. 지연·픽셀 잡음은 `config/sim_camera.yaml` (0이면 끔) |

**입력** `/flir_camera/image_raw` (sensor_msgs/Image, `bayer_rggb8`, 1920×1200, 약 37 fps)
**출력** `/perception/lane_center` (nav_msgs/Path, frame `base_link`, 차선을 찾았을 때만)

**카메라**: FLIR Blackfly S (BFS-U3-23S3). 실차 launch(`car-*.launch.py`)가 드라이버까지 실행. 따로 띄울 때 (수업 IRCV 3주차와 같은 명령):

```bash
ros2 launch spinnaker_camera_driver driver_node.launch.py camera_type:=blackfly_s serial:="'<카메라 시리얼>'"
ros2 topic hz /flir_camera/image_raw        # 영상 수신 확인
```

- `bayer_rggb8`은 `cv_bridge`의 `bgr8` 변환으로 색이 맞게 나옴 (2026-11-19 확인: 노란색 → HSV H 26).
  OpenCV로 직접 바꿀 때는 ROS `rggb8` = OpenCV `COLOR_BayerBG2BGR`. `RG`를 쓰면 노란 테이프가 하늘색으로 나옴
- 설정: `f1_perception/config/lane_detection.yaml`. **바닥 보정값(`calib_pixels`, `calib_ground`)이 없으면 노드 시작 안 됨** ([docs/calibration.md](../docs/calibration.md) 2장)
- 시연장 값: HSV (19,70,60)~(35,255,255), 차선 폭 1.10 m
- 테이프 마스크 방식은 launch 인자 `camera_model`(auto / mlp / hsv)로 선택. 뒤 단계는 마스크(0/255 이미지)만 받음
- 바닥 좌표 변환은 호모그래피. 네 바닥 점은 카메라 내부값(`config/camera_info.yaml`)과 extrinsic(`bringup/f1_bringup/config/vehicle.yaml`)으로 투영해 구함
- 카메라–LiDAR extrinsic 보정 도구는 저장소 맨 위 `tools/lidar_camera_calib.py` ([tools/README.md](../tools/README.md))
- 단독 실행: `ros2 run f1_perception lane_detection_node --ros-args --params-file <설정 yaml>`
- 노란색 범위 확인: `ros2 run f1_perception check_mask 사진.jpg --config <설정 yaml>` → `사진_mask.png`
- 테스트: `colcon test --packages-select f1_perception` (가짜 카메라 화면으로 직선, 커브, 한쪽 선만 보일 때 확인)
