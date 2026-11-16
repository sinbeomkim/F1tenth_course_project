# perception — 인지

카메라 영상에서 바닥의 노란 테이프 차선을 찾아 차선 중앙선을 낸다.

| 패키지 | 노드 / 도구 | 하는 일 |
| --- | --- | --- |
| `f1_perception` | `lane_detection_node` | 영상 → 노란색 마스크(HSV) → 바닥 좌표 → 좌/우 선 → 중앙선 |
| | `check_mask` | 사진 파일로 노란색 범위 확인 (ROS 노드 아님) |

**입력** `/camera/image_raw` (sensor_msgs/Image)
**출력** `/perception/lane_center` (nav_msgs/Path, frame `base_link`, 차선을 찾았을 때만)

- 설정: `f1_perception/config/lane_detection.yaml`. **바닥 보정값(`calib_pixels`, `calib_ground`)을 채워야 노드가 뜬다** ([docs/calibration.md](../docs/calibration.md) 2장).
- 바닥 좌표 변환은 지금 호모그래피다. 팀 방식은 **카메라 내부값 + extrinsic**이고, 바꾸는 일이 남아 있다 (같은 문서 2장, README 8장).
  extrinsic은 `bringup/f1_bringup/config/vehicle.yaml`에서 받는다.
- 혼자 띄우기: `ros2 run f1_perception lane_detection_node --ros-args --params-file <설정 yaml>`
- 노란색 범위 확인: `ros2 run f1_perception check_mask 사진.jpg --config <설정 yaml>` → `사진_mask.png`
- 테스트: `colcon test --packages-select f1_perception` (가짜 카메라 화면으로 직선, 커브, 한쪽 선만 보일 때를 확인)
- YOLO 등으로 바꿀 때는 `yellow_mask` 함수만 바꾼다. 뒤 단계는 마스크(0/255 이미지)만 받는다.
