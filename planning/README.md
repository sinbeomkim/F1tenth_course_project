# planning — 판단

제어기 셋(gap follow, 레이스라인, 차선 추종)의 명령 중 지금 쓸 것 하나를 골라 `/drive`로 보낸다.

| 패키지 | 노드 | 하는 일 |
| --- | --- | --- |
| `f1_planning` | `drive_selector_node` | 카메라 구간 판단(LiDAR 양옆 벽) + 주행 방식 선택 |

**입력** `/scan`, `/perception/lane_center`, `/control/{gap,raceline,lane}_drive`
**출력** `/drive` (최종 명령), `/planning/drive_mode` (gap / raceline / lane / stop)

- 규칙은 README 3장과 `f1_planning/drive_selector_node.py` 맨 위 설명.
- 설정: `f1_planning/config/drive_selector.yaml`. 시연장에서 확인할 값: `wall_far_m`(통로 폭의 절반 + 0.5), `guard_enter_m`/`guard_exit_m`(차선 폭에 맞춤), `lane_ahead_speed_mps`(카메라 구간 앞 속도 상한, 지금 3.0).
- 테스트: `colcon test --packages-select f1_planning`
