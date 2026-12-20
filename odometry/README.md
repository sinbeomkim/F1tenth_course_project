# odometry — 바퀴 odom 보정

위치추정(로컬라이제이션)이 아닌 바퀴 odom 보정. 주행이 반응형(gap follow + 차선 추종)이라 맵과 위치추정은 사용하지 않음
(레이스라인, SLAM 맵, particle filter는 2026-11-29에 제거. 2026-12-19에 폴더 이름을 `localization` → `odometry`로 변경).

| 패키지 | 노드 | 하는 일 |
| --- | --- | --- |
| `f1_odometry` | `vesc_odom_node` | 실차 바퀴 odom. f1tenth_system `vesc_to_odom` 대신 `/odom_corrected`와 TF odom → base_link 발행 (속도 부호 수정, 좌우 조향 gain 분리). 값은 `bringup/f1_bringup/config/vesc.yaml`, 보정 과정은 [docs/calibration.md](../docs/calibration.md) 1장 |

**출력** `/odom_corrected` (뒤축 기준) → 제어의 `lane_follow`가 지연 보정에 사용 (`race.launch.py mode:=car camera:=true`)

- 실행: `car-*.launch.py`가 함께 실행 (메인 README 4.2)
- 테스트: `colcon test --packages-select f1_odometry`
