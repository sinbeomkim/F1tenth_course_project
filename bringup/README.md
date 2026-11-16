# bringup — 전체 실행과 차량 상수

| 패키지 | 파일 | 하는 일 |
| --- | --- | --- |
| `f1_bringup` | `launch/race.launch.py` | gap follow + 판단 + (레이스라인) + (카메라 인지·차선 추종)을 한 번에 띄운다 |
| | `config/vehicle.yaml` | 차량 상수의 단일 출처 (축거, 차폭, LiDAR 위치, 무게중심 위치) |

- 사용법은 README 5장과 `race.launch.py` 맨 위 설명.
- `mode:=sim`과 `mode:=car`는 위치 토픽과 그 기준점만 다르다 (시뮬 `/ego_racecar/odom` 무게중심, 실차 `/pf/pose/odom` LiDAR).
- 차량 상수를 바꾸면 수업 코드(`control/gap_follow/reactive_node.py`, `control/wall_follow/wall_follow_node.py`) 안의 같은 값도 맞춘다.
