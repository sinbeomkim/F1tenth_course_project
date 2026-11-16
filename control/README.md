# control — 제어

조향각과 속도를 계산한다. 각 제어기는 자기 토픽에만 내고, 무엇을 쓸지는 판단(planning)이 정한다.

| 패키지 | 노드 | 하는 일 | 출력 |
| --- | --- | --- | --- |
| `gap_follow` | `reactive_node.py` | LiDAR로 가장 깊고 넓은 빈 곳을 따라간다 (수업 코드) | `/drive` → launch가 `/control/gap_drive`로 바꿔 연결 |
| `wall_follow` | `wall_follow_node.py` | 왼쪽 벽 거리 유지 PID (수업 코드, 시연에는 안 씀) | `/drive` |
| `f1_control` | `raceline_follow_node` | 레이스라인 CSV를 Pure Pursuit로 따라간다. 위치가 이상하거나 앞에 장애물이 있으면 명령을 멈춘다 | `/control/raceline_drive` |
| | `lane_follow_node` | 인지가 낸 차선 중앙선을 Pure Pursuit로 따라간다 | `/control/lane_drive` |

- 설정: `f1_control/config/raceline_follow.yaml`, `lane_follow.yaml`. 차량 상수는 `bringup/f1_bringup/config/vehicle.yaml`.
- 조향 한계는 노드가 자르지 않는다. 실차에서는 VESC 설정(`vesc.yaml`)이 서보 범위로 자른다 ([docs/calibration.md](../docs/calibration.md) 1장).
- 테스트: `colcon test --packages-select f1_control` (타원 레이스라인을 자전거 모델로 한 바퀴, 장애물 양보, 위치 이상)
- gap follow 시뮬 회귀: `python3 gap_follow/test/sim_regression.py` (사용법은 파일 맨 위). gap follow를 고치면 결과를 PR에 적는다.
