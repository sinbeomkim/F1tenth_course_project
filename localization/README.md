# localization — 바퀴 odom 보정

레이스라인과 위치추정(SLAM 맵, particle filter, 테이프 맵)은 2026-11-29에 뺐다. 남은 것은 실차 바퀴 odom뿐이다.

| 패키지 | 노드 | 하는 일 |
| --- | --- | --- |
| `f1_localization` | `vesc_odom_node` | 실차 바퀴 odom. f1tenth_system `vesc_to_odom` 대신 `/odom_corrected`와 TF odom → base_link를 낸다 (속도 부호를 맞추고 좌우 조향 gain을 따로 쓴다). 값은 `bringup/f1_bringup/config/vesc.yaml`, 보정은 [docs/calibration.md](../docs/calibration.md) 1장 |

**출력** `/odom_corrected` (뒤축 기준) → 제어의 `lane_follow`가 지연 보정에 쓴다 (`race.launch.py mode:=car camera:=true`).

- 실행: README 5장 실차 터미널 3.
- 테스트: `colcon test --packages-select f1_localization`
