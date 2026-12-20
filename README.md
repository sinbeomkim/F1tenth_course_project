# F1TENTH 자율주행 레이싱 — F1RST 팀

2026 자동차공학실험 최종 시연 코드. ROS 2 Humble, Python.

## 1. 팀

**팀 이름**: F1RST

**팀원**: 김민재 · 김나원 · 김신범 · 조예은

**발표자료**: [2026_자동차공학실험-F1RST.pptx](2026_자동차공학실험-F1RST.pptx), [2026_자동차공학실험-F1RST.pdf](2026_자동차공학실험-F1RST.pdf)

## 2. 프로젝트 소개

**미션**: 시연 트랙 3바퀴 완주 (최대 5분)

| 구간 | 비율 | 환경 | 주행 방식 |
| --- | --- | --- | --- |
| 라이다 구간 | 약 3/4 | 파이프(덕트) 벽 사이 통로, 박스 장애물 | LiDAR Follow the Gap |
| 카메라 구간 | 약 1/4 | 벽 없음, 바닥 좌우 노란 테이프 차선 | 카메라 차선 중앙 추종 |

**차량**: Traxxas Slash 4x4 기반 F1TENTH, Jetson Orin Nano, YDLIDAR TEA (300°), FLIR Blackfly S 카메라, VESC + 4100KV 모터

**접근**: 맵과 위치추정 없이 매 순간 센서 값으로 판단하는 반응형 주행.
라이다 구간은 Follow the Gap, 카메라 구간은 차선 중앙 추종, 두 구간 사이 전환은 판단 노드(drive_selector)가 담당.
창의·도전 과제로 카메라 구간 안의 장애물을 카메라 차선과 LiDAR 점을 합쳐 피하는 주행 추가.

### 노드 구성

```text
카메라 ─▶ lane_detection ─ /perception/lane_center ─┬─▶ lane_follow ─ /control/lane_drive ─┐
LiDAR /scan ─────────────────────────────────────────┼─▶ gap_follow ── /control/gap_drive ──┤
                                                     │                                      ▼
                                /scan + lane_center ─┴──────────────▶ drive_selector ─▶ /drive ─▶ ackermann_mux ─▶ VESC
VESC /sensors/core ─▶ vesc_odom_node ─ /odom_corrected ─▶ lane_follow (영상 지연 보정)

창의·도전: lane_center + /scan ─▶ lane_obstacle ─ /perception/lane_center_avoid ─▶ lane_follow
                                               └ /perception/lane_obstacle_m, path_blocked_m ─▶ drive_selector (감속·정지)
```

| 노드 | 패키지 | 하는 일 |
| --- | --- | --- |
| `gap_follow` (`reactive_node.py`) | `control/gap_follow` | 라이다 구간 주행 명령 |
| `lane_detection` | `perception/f1_perception` | 노란 테이프 검출, 차선 중앙선 |
| `lane_follow` | `control/f1_control` | 중앙선 Pure Pursuit 추종 |
| `drive_selector` | `planning/f1_planning` | 구간 판단, gap / lane / stop 중 명령 선택 |
| `vesc_odom_node` | `odometry/f1_odometry` | 바퀴 odom 보정 |
| `lane_obstacle` | `perception/f1_perception` | 창의·도전: 차선 안 장애물 회피 경로 |

## 3. 구현 알고리즘

### 3.1 라이다 구간: Follow the Gap 개선

`control/gap_follow/reactive_node.py`. 수업 Follow the Gap(최근접 점 Safety Bubble → 최장 Gap → 가장 먼 빔)에서 출발.
`/scan` 한 번마다 아래 순서로 처리.

1. **전처리**: 전방 150°만 사용, NaN·inf 정리
2. **Disparity Extender**: 인접 빔 거리 차가 0.5 m를 넘는 곳을 장애물 모서리로 보고,
   가까운 쪽 거리를 차폭 절반 0.155 m + 여유 0.11 m = 0.265 m만큼 옆으로 확장.
   장애물이 멀리 있을 때부터 차폭만큼 비켜난 방향을 목표로 잡아 미리 회피
3. **이동평균**: 9빔 평균으로 노이즈 제거, 최근접 장애물에 안전 반경
4. **Gap 선택**: 깊이 우선, 깊이가 같으면 폭. 직전에 고른 Gap에 가산점을 줘서 장애물 앞 좌우 흔들림 방지
5. **목표점**: lookahead(속도 비례, 2~5 m) 안에서 Gap 구간 중앙
6. **Pure Pursuit**: 뒤축 기준 조향각, 저역통과 필터
7. **궤적 충돌 검사**: 조향 후보 33개마다 원호 경로를 따라 차체 사각형을 옮기며 300° 전체 스캔과 접촉 확인.
   검사 거리 안에서 닿는 조향이면 가장 가까운 안전 조향으로 대체.
   확장 여유를 작게 둬서 좁은 통로도 지나갈 길로 보고, 차체 접촉은 이 검사로 따로 확인
8. **속도 결정**: 세 기준 중 최솟값
   - 제동: v = √(2 · 3.5 · (남은 거리 − 0.4))
   - 코너링: v = √(7.0 · R), R = 축거 / tan|δ|
   - 조향각: 0.24 rad까지 꺾을수록 최고 속도에서 최저 속도로 (제곱 곡선)
   - 장애물 옆을 0.08 m 안으로 지나면 1.5초 동안 1.2 m/s 이하

### 3.2 구간 전환: drive_selector

`planning/f1_planning/f1_planning/drive_selector_node.py`, 설정 `planning/f1_planning/config/drive_selector.yaml`.

| 상황 | 쓰는 명령 |
| --- | --- |
| 라이다 구간 | gap follow (명령이 끊기면 정지) |
| 카메라 구간 | 차선 추종 (차선을 놓치면 정지. 벽 없는 곳에서 gap follow는 빈 공간 쪽으로 차를 끌고 감) |

- **진입**: 노란 테이프 중앙선이 0.5초 동안 계속 보이면 카메라 구간
- **진입 전후 감속**: 테이프가 0.3초 보인 때부터 진입 후 1.0초까지 속도 상한 1.0 m/s
- **복귀**: 테이프가 안 보이고 차 옆 1.3 m 안 양쪽에 벽이 0.2초 이어지면 라이다 구간.
  진입 2초 뒤부터는 테이프가 보여도 양옆 벽만으로 복귀 (출구 테이프가 파이프 입구까지 이어지는 경우)

### 3.3 카메라 구간: 테이프 검출과 차선 추종

`perception/f1_perception/f1_perception/lane_detection_node.py`, `control/f1_control/f1_control/lane_follow_node.py`.

1. **테이프 마스크**: 학습형 테이프 인식. HSV 자동 라벨과 시연장 프레임으로 작은 MLP를 학습하고,
   실행 때는 HSV 전체를 표(LUT)로 바꿔 조회 (`config/tape_mlp.npz`). `camera_model:=hsv`면 HSV 범위 규칙
2. **바닥 좌표**: 바닥 보정점 4개로 구한 호모그래피로 영상 → 차 기준 바닥 좌표 [m] (BEV). 0.6~2.0 m 앞만 사용
3. **좌/우 테이프**: 테이프 덩어리마다 테이프를 따라 점을 줄 세우고, 차에 가까운 끝이 직전 중앙선의 왼쪽인지 오른쪽인지로 구분
4. **중앙선**: 테이프 점마다 테이프에 수직으로 차선 폭 절반(0.55 m)만큼 안쪽으로 옮긴 점. 차 앞을 가로지르는 커브 테이프도 처리
5. **차선 추종**: 중앙선 위 1.0 m 앞 목표점으로 Pure Pursuit. 사진을 찍은 뒤 차가 움직인 만큼 중앙선을 odom으로 옮겨 영상 지연 보정.
   랩 주행 기준 곧은 구간 2.0 m/s, 커브 1.0 m/s. 중앙선이 0.2초 넘게 끊기면 조향 0 (구간 출구)

### 3.4 창의·도전: 카메라 구간 장애물 회피

`perception/f1_perception/f1_perception/lane_obstacle_node.py`, 실행 `car-creative.launch.py`.

LiDAR만으로는 점이 차선 안인지 밖인지 모름 → 카메라 차선(바닥 좌표)과 LiDAR 점을 같은 차 기준 좌표에서 비교.

- 카메라 중앙선에서 ±0.45 m 안의 LiDAR 점만 차선 안 장애물. 차선 밖 상자·덕트는 무시
- 장애물이 2 m 안: 0.7 m/s로 감속, 차선 안에서 빈 폭이 넓은 쪽 한가운데로 중앙선을 옮겨 추종. 장애물을 지날 때까지 같은 쪽 유지
- 옮긴 경로에도 차가 지나갈 폭(0.40 m)이 없으면 LiDAR 앞 0.6 m에서 0.3초 확인 후 정지, 치우면 다시 출발
- 확인 영상 `/perception/obstacle_image`: 카메라–LiDAR 보정값(`vehicle.yaml`)으로 LiDAR 점을 영상에 투영
- 창의·도전 주행은 카메라 구간만 (gap follow로 넘어가지 않음)

### 3.5 차량 odom: vesc_odom_node

`odometry/f1_odometry/f1_odometry/vesc_odom_node.py`. VESC 모터 ERPM과 서보 값으로 `/odom_corrected`(뒤축 기준) 계산.
기본 드라이버 노드는 전진할 때 속도 부호가 반대이고 조향 gain이 하나뿐이라, 좌우 조향 gain을 따로 쓰는 노드로 교체
(같은 서보 이동에 좌우 꺾이는 정도가 다른 차). 보정 과정은 [docs/calibration.md](docs/calibration.md) 1장.

## 4. 코드 실행 방법

### 4.1 설치와 빌드

필요한 것: Ubuntu 22.04, ROS 2 Humble, F1TENTH 차량 드라이버 [f1tenth_system](https://github.com/f1tenth/f1tenth_system)
(`~/f1tenth_ws`), 카메라 드라이버 `spinnaker_camera_driver`. Jetson 처음 설치는 `bash install_scripts/jetson_setup.sh`.

```bash
mkdir -p ~/wall_follow/src && cd ~/wall_follow/src
git clone https://github.com/sinbeomkim/F1tenth_course_project.git f1tenth_wall_gap_follow
cd ~/wall_follow
source /opt/ros/humble/setup.bash && source ~/f1tenth_ws/install/setup.bash
colcon build
source install/setup.bash                  # 새 터미널마다
```

터미널 설정 (Jetson, 노트북 모두 `~/.bashrc`):

```bash
export ROS_DOMAIN_ID=<번호>   # 차마다 다른 번호. 같으면 다른 팀 /drive가 섞일 수 있음
# 1920×1200 영상이 노드 사이에서 빠지지 않게 하는 DDS 설정
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/wall_follow/src/f1tenth_wall_gap_follow/bringup/f1_bringup/config/fastdds_large_images.xml
```

### 4.2 실차 주행

차량 드라이버, 카메라, odom, 주행 노드를 launch 하나로 실행 (`f110`은 따로 띄우지 않음). 모든 주행은 반시계 방향.

```bash
source ~/f1tenth_ws/install/setup.bash && source ~/wall_follow/install/setup.bash
```

| 주행 | launch | 라이다 구간 (gap follow) | 카메라 구간 (차선 추종) |
| --- | --- | --- | --- |
| 랩1 | `car-lap1.launch.py` | 0.7~1.5 m/s | 곧은 곳 2.0, 커브·출구 1.0 m/s |
| 랩2 | `car-lap2.launch.py` | 1.0~2.5 m/s | 곧은 곳 2.0, 커브·출구 1.0 m/s |
| 랩3 | `car-lap3.launch.py` | 1.0~3.0 m/s | 곧은 곳 2.0, 커브·출구 1.0 m/s |
| 창의·도전 | `car-creative.launch.py` | 사용 안 함 (카메라 구간만 주행) | 1.0 m/s, 장애물 2 m 안 0.7 m/s, 막히면 0.6 m 앞 정지 |

공통: 카메라 구간 진입 전후 1.0 m/s 상한, 테이프 검출은 학습 모델(MLP → LUT).
gap follow 속도는 직선 최고 ~ 최대 조향 때 최저 (조향할수록 감속).

#### 랩1: 라이다 구간 최고 1.5 m/s

```bash
ros2 launch f1_bringup car-lap1.launch.py record:=lap1
```

#### 랩2: 라이다 구간 최고 2.5 m/s

```bash
ros2 launch f1_bringup car-lap2.launch.py record:=lap2
```

#### 랩3: 라이다 구간 최고 3.0 m/s

```bash
ros2 launch f1_bringup car-lap3.launch.py record:=lap3
```

#### 창의·도전: 카메라 구간 장애물 회피

```bash
ros2 launch f1_bringup car-creative.launch.py record:=creative
ros2 run rqt_image_view rqt_image_view /perception/obstacle_image   # 확인 영상 (빨강 = 차선 안 장애물)
```

#### 공통 사용법

- **조이스틱**: RB를 누르고 있는 동안만 자율 주행, 떼면 정지. LB는 수동 주행
- `record:=이름`: `~/bags`에 녹화 (60초마다 분할). 빼면 녹화 안 함
- `camera_model:=hsv`: 테이프 검출을 학습 모델 대신 HSV 규칙으로
- 다른 속도 시험: `ros2 launch f1_bringup car-CCW.launch.py gap_max_speed:=2.0 gap_min_speed:=1.0 lane_straight_speed:=2.0`.
  인자 설명은 `bringup/f1_bringup/launch/car.launch.py` 맨 위
- 지금 쓰는 명령 확인: `ros2 topic echo /planning/drive_mode` (gap / lane / stop)

### 4.3 시뮬레이터

[f1tenth_gym_ros](https://github.com/f1tenth/f1tenth_gym_ros) 기반 시뮬 (`~/f1sim_C`). 시연 트랙 모양 맵과 가상 카메라 사용.
시뮬 `config/sim.yaml`의 `map_path`를 `<저장소>/tools/sim/demo_track`(확장자 없이 절대 경로)으로 설정.

```bash
ros2 launch f1_bringup sim_test.launch.py      # 시뮬 + RViz + 주행(가상 카메라 포함) + 기록, Ctrl+C로 종료
python3 tools/sim/analyze_run.py ~/sim_runs/<기록>.csv   # 기록 요약
python3 tools/sim_regression.py                # gap follow 시뮬 회귀 (여러 출발점 충돌 수)
```

### 4.4 bag 재생과 분석

```bash
ros2 launch f1_bringup bag.launch.py bag:=$HOME/bags/<bag 폴더> rate:=0.6   # 녹화한 센서로 인지·판단 다시 실행
python3 tools/transition_report.py ~/bags/<bag 폴더>                         # 라이다 → 카메라 전환을 통과마다 비교
```

### 4.5 테스트

```bash
cd ~/wall_follow
colcon test --packages-select f1_perception f1_planning f1_control f1_odometry
colcon test-result --verbose
cd src/f1tenth_wall_gap_follow/control/gap_follow && python3 -m pytest test   # gap follow
```

`No module named '_pytest.scope'`로 실패하면 `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`을 앞에 붙여 실행.

## 5. 폴더 구조

```text
f1tenth_wall_gap_follow/
├── perception/   f1_perception   lane_detection, lane_obstacle(창의·도전), 가상 카메라, 테이프 학습 도구
├── planning/     f1_planning     drive_selector
├── control/      gap_follow      Follow the Gap (수업 코드에서 개선)
│                 f1_control      lane_follow (Pure Pursuit)
├── odometry/     f1_odometry     vesc_odom_node
├── bringup/      f1_bringup      실차·시뮬·bag launch, 차량 상수 vehicle.yaml, VESC 설정 vesc.yaml, LiDAR 설정
├── tools/                        개발 도구: 시뮬 맵·기록, 시뮬 회귀, 카메라–LiDAR 보정, bag 전환 분석
├── install_scripts/              Jetson 처음 설치
└── docs/                         보정 기록(calibration.md), bag·학습(rosbag_camera.md), 수업 원본 안내
```

영역마다 README 있음. 기여 규칙은 [CONTRIBUTING.md](CONTRIBUTING.md).

## 6. 라이선스와 출처

수업 시작 코드는 MIT License로 배포된 F1TENTH Lab 3, Lab 4 템플릿을 기반으로 2026 AI Boot Camp가 수정한 것. 자세한 내용은 [LICENSE](LICENSE).
