# planning — 판단

제어기 둘(gap follow, 차선 추종)의 명령 중 지금 쓸 하나를 골라 `/drive`로 전달.

| 패키지 | 노드 | 하는 일 |
| --- | --- | --- |
| `f1_planning` | `drive_selector_node` | 카메라 구간 판단(노란 테이프, LiDAR 양옆 벽) + 주행 방식 선택 |

**입력** `/scan`, `/perception/lane_center`, `/control/{gap,lane}_drive` (창의·도전: `/perception/lane_obstacle_m`, `/perception/path_blocked_m`)
**출력** `/drive` (최종 명령), `/planning/drive_mode` (gap / lane / stop)

- 규칙: 메인 README 3.2, `f1_planning/drive_selector_node.py` 맨 위 설명
- 설정: `f1_planning/config/drive_selector.yaml`. 시연장에서 확인할 값: `wall_far_m`(통로 폭의 절반 + 0.5), `lane_ahead_speed_mps`(카메라 구간 앞·진입 직후 속도 상한, 현재 1.0), `entry_settle_s`(진입 뒤 상한 유지 시간, 1.0), `enter_open_sides`(0 = 진입 때 옆 벽 확인 안 함)
- 창의·도전 설정(`camera_only`, `obstacle_stop_m` 등)은 `car-creative.launch.py`에서만 켜짐. 랩 주행에서는 꺼짐
- bag 분석: 저장소 맨 위 `tools/transition_report.py <bag>`. 실차 bag에서 라이다 → 카메라 구간 전환을 통과마다 뽑아 수정 전후 비교 (사용법은 파일 맨 위)
- 테스트: `colcon test --packages-select f1_planning`
