# tools — 개발 도구

주행 중에 실행되는 노드가 아닌, 개발 과정에서 쓴 스크립트. 발표 06 "사용한 도구" 슬라이드의 도구 모음.

| 파일 | 하는 일 |
| --- | --- |
| `sim/demo_track.yaml`(+ 이미지), `sim/demo_track_floor.yaml` | 시연 트랙 모양 시뮬 맵과 바닥 그림 (`sim/make_demo_track.py`로 생성). 시뮬 `sim.yaml`의 `map_path`를 `tools/sim/demo_track`으로 설정 |
| `sim/sim_recorder.py`, `sim/analyze_run.py`, `sim/make_run_video.py` | 시뮬 주행 기록·요약·영상 (`sim_test.launch.py`가 기록기 실행) |
| `sim_regression.py` | gap follow 시뮬 회귀: 여러 출발점에서 주행해 충돌 수 집계 (사용법은 파일 맨 위) |
| `lidar_camera_calib.py` | 카메라–LiDAR extrinsic 보정 (상자 방법, solvePnP). 결과는 `bringup/f1_bringup/config/vehicle.yaml` ([docs/calibration.md](../docs/calibration.md) 2장) |
| `transition_report.py` | 실차 bag에서 라이다 → 카메라 구간 전환을 통과마다 뽑아 수정 전후 비교 |

ROS 패키지 안에 있어야 하는 도구는 해당 패키지에 위치: 시뮬 가상 카메라 `sim_camera_node`, 테이프 색 학습 `train_tape`·`export_labels`,
HSV 범위 확인 `check_mask` (모두 `perception/f1_perception`, `ros2 run f1_perception <이름>`), bag 재생 `bringup/f1_bringup/launch/bag.launch.py`.
