# planning — 판단

제어기 둘(gap follow, 차선 추종)의 명령 중 지금 쓸 것 하나를 골라 `/drive`로 보낸다.

| 패키지 | 노드 | 하는 일 |
| --- | --- | --- |
| `f1_planning` | `drive_selector_node` | 카메라 구간 판단(LiDAR 양옆 벽) + 주행 방식 선택 |

**입력** `/scan`, `/perception/lane_center`, `/control/{gap,lane}_drive`
**출력** `/drive` (최종 명령), `/planning/drive_mode` (gap / lane / stop)

- 규칙은 README 3장과 `f1_planning/drive_selector_node.py` 맨 위 설명.
- 설정: `f1_planning/config/drive_selector.yaml`. 시연장에서 확인할 값: `wall_far_m`(통로 폭의 절반 + 0.5), `lane_ahead_speed_mps`(카메라 구간 앞·진입 직후 속도 상한, 지금 1.5), `entry_settle_s`(진입 뒤 상한 유지 시간, 1.0), `enter_open_sides`(1 = 한쪽 벽만 끝나도 넘겨받음).
- 테스트: `colcon test --packages-select f1_planning`
