# bringup — 전체 실행과 차량 상수

| 패키지 | 파일 | 하는 일 |
| --- | --- | --- |
| `f1_bringup` | `launch/car-lap1.launch.py`, `car-lap2`, `car-lap3` | 실차 랩 주행 (반시계). gap follow·카메라 구간 속도만 다름 |
| | `launch/car-creative.launch.py` | 창의·도전: 카메라 구간만, 차선 안 LiDAR 장애물 회피 (`lane_obstacle_node`) |
| | `launch/car-CCW.launch.py`, `launch/car.launch.py` | 실차 전체 실행: 차량 드라이버 + 카메라 + 바퀴 odom + `race.launch.py` (+ 녹화). 위 launch들의 바탕 |
| | `launch/race.launch.py` | gap follow + 판단 + (카메라 인지·차선 추종) 실행 (`mode:=car` / `mode:=sim`) |
| | `launch/sim_test.launch.py` | 시뮬 시험 전체 실행: 시뮬 + RViz + 주행(가상 카메라) + 기록기 |
| | `launch/bag.launch.py` | 녹화한 실차 bag을 gap follow·인지·판단에 다시 입력 |
| | `config/vehicle.yaml` | 차량 상수의 단일 출처 (축거, 차폭, LiDAR 위치, 무게중심 위치, 카메라–LiDAR extrinsic) |

- 사용법: 메인 README 4장, `race.launch.py` 맨 위 설명
- `mode:=sim`과 `mode:=car`의 차이는 차선 추종이 쓰는 odom뿐 (시뮬 `/ego_racecar/odom` 무게중심, 실차 `/odom_corrected` 뒤축)
- 차량 상수를 바꾸면 수업 코드(`control/gap_follow/reactive_node.py`) 안의 같은 값도 함께 수정
