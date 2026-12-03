# planning — 판단

제어기 둘(gap follow, 차선 추종)의 명령 중 지금 쓸 것 하나를 골라 `/drive`로 보낸다.

| 패키지 | 노드 | 하는 일 |
| --- | --- | --- |
| `f1_planning` | `drive_selector_node` | 카메라 구간 판단(LiDAR 양옆 벽) + 주행 방식 선택 |

**입력** `/scan`, `/perception/lane_center`, `/control/{gap,lane}_drive`
**출력** `/drive` (최종 명령), `/planning/drive_mode` (gap / lane / stop)

- 규칙은 README 3장과 `f1_planning/drive_selector_node.py` 맨 위 설명.
- `f1_planning/config/drive_selector.yaml`에서 카메라 진입 시 한쪽 벽을 보는 거리(`wall_entry_far_m`, 0.90 m)와 양쪽 파이프 벽을 보는 거리(`wall_far_m`, 1.30 m)를 조정한다. 카메라 구간 앞 속도 상한(`lane_ahead_speed_mps`)은 3.0 m/s다.
- 테스트: `colcon test --packages-select f1_planning`
