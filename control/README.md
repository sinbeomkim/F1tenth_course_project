# control — 제어

조향각과 속도 계산. 각 제어기는 자기 토픽에만 명령을 내고, 어느 명령을 쓸지는 판단(planning)이 결정.

| 패키지 | 노드 | 하는 일 | 출력 |
| --- | --- | --- | --- |
| `gap_follow` | `reactive_node.py` | LiDAR로 가장 깊고 넓은 빈 공간 추종 (수업 코드에서 개선) | `/drive` → launch에서 `/control/gap_drive`로 remap |
| `f1_control` | `lane_follow_node` | 인지가 낸 차선 중앙선을 Pure Pursuit로 추종. 사진을 찍은 뒤 차가 움직인 만큼 중앙선을 `/odom`으로 옮겨 사용 (지연 보정, `compensate_latency`) | `/control/lane_drive` |

- 설정: `f1_control/config/lane_follow.yaml`. 차량 상수는 `bringup/f1_bringup/config/vehicle.yaml`
- 지연 보정: 인지 지연(시뮬 측정 0.15~0.2 s)만큼 늦게 꺾어 카메라 구간에서 약 2초 주기로 생기던 출렁임(위아래 0.37 m)을
  0.05 m로 줄임. 화면 녹화 부하에서도 같은 결과 (2026-11-22 시뮬). 실차에서는 `/odom`의 회전량이 맞아야 하므로
  [calibration.md](../docs/calibration.md) 1장 9단계(odom 축거)가 먼저
- 조향 한계는 노드에서 자르지 않음. 실차에서는 VESC 설정(`bringup/f1_bringup/config/vesc.yaml`)이 서보 범위로 제한 ([docs/calibration.md](../docs/calibration.md) 1장)
- 테스트: `colcon test --packages-select f1_control` (차선 추종 조향, 지연 보정 계산)
- gap follow 시뮬 회귀: `python3 ../tools/sim_regression.py` (사용법은 파일 맨 위). gap follow 수정 시 결과를 PR에 기록
