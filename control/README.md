# control — 제어

조향각과 속도를 계산한다. 각 제어기는 자기 토픽에만 내고, 무엇을 쓸지는 판단(planning)이 정한다.

| 패키지 | 노드 | 하는 일 | 출력 |
| --- | --- | --- | --- |
| `gap_follow` | `reactive_node.py` | LiDAR로 가장 깊고 넓은 빈 곳을 따라간다 (수업 코드) | `/drive` → launch가 `/control/gap_drive`로 바꿔 연결 |
| `wall_follow` | `wall_follow_node.py` | 왼쪽 벽 거리 유지 PID (수업 코드, 시연에는 안 씀) | `/drive` |
| `f1_control` | `lane_follow_node` | 인지가 낸 차선 중앙선을 Pure Pursuit로 따라간다. 사진을 찍은 뒤 차가 움직인 만큼 중앙선을 `/odom`으로 옮겨 쓴다 (지연 보정, `compensate_latency`) | `/control/lane_drive` |

- 설정: `f1_control/config/lane_follow.yaml`. 차량 상수는 `bringup/f1_bringup/config/vehicle.yaml`.
- 지연 보정: 인지 지연(시뮬 측정 0.15~0.2 s)만큼 늦게 꺾어 카메라 구간에서 약 2초 주기로 출렁이던 것(위아래 0.37 m)을
  0.05 m로 줄였다. 화면 녹화 부하에서도 같다 (2026-11-22 시뮬). 실차에서는 `/odom`의 회전량이 맞아야 하므로
  [calibration.md](../docs/calibration.md) 1장 9단계(odom 축거)를 먼저 한다.
- 조향 한계는 노드가 자르지 않는다. 실차에서는 VESC 설정(`bringup/f1_bringup/config/vesc.yaml`)이 서보 범위로 자른다 ([docs/calibration.md](../docs/calibration.md) 1장).
- 테스트: `colcon test --packages-select f1_control` (차선 추종 조향, 지연 보정 계산)
- gap follow 시뮬 회귀: `python3 gap_follow/test/sim_regression.py` (사용법은 파일 맨 위). gap follow를 고치면 결과를 PR에 적는다.
