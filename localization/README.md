# localization — 로컬라이제이션

맵을 만들고, 맵 위에서 차 위치를 추정한다.

| 패키지 | 노드 / launch | 하는 일 |
| --- | --- | --- |
| `f1_localization` | `mapping.launch.py` | SLAM(slam_toolbox)으로 맵 만들기. `tape_map:=맵.yaml`을 주면 대신 카메라 테이프를 그 맵에 옮긴다 |
| | `tape_mapping_node` | 인지가 낸 차선 양옆을 `/pf/pose/odom` 위치로 맵 좌표에 옮겨 맵 이미지에 벽으로 칠한다 (레이스라인 계산용 맵) |
| | `localize.launch.py` | 저장한 맵 + particle filter(`~/f1tenth_ws`의 `particle_filter`) |
| | `vesc_odom_node` | 실차 바퀴 odom. f1tenth_system `vesc_to_odom` 대신 `/odom_corrected`와 TF odom → base_link를 낸다 (속도 부호를 맞추고 좌우 조향 gain을 따로 쓴다). 값은 `bringup/f1_bringup/config/vesc.yaml`, 보정은 [docs/calibration.md](../docs/calibration.md) 1장 |

**출력** `/pf/pose/odom` (particle filter, LiDAR 위치 기준) → 제어의 `raceline_follow`가 받는다.

- **위치추정에는 원본 맵**, 레이스라인 계산에는 테이프 맵을 쓴다. 라이다에 안 보이는 테이프가 위치추정 맵에 있으면 위치가 틀어진다.
- 설정: `f1_localization/config/slam_toolbox.yaml`(slam_toolbox 기본값에서 바꾸는 것만), `tape_mapping.yaml`. particle filter 설정은 그 패키지의 `config/localize.yaml`.
- 절차: [docs/raceline.md](../docs/raceline.md)
- 테스트: `colcon test --packages-select f1_localization`
- particle filter는 TF를 `/map` → `/laser`(앞에 `/`)로 따로 낸다. 그래서 우리 노드는 위치를 TF가 아니라 `/pf/pose/odom`에서 받는다.
- 시연장에서 꼭 확인: 벽이 없는 카메라 구간에서도 particle filter 위치가 유지되는가 (bag으로 확인).
