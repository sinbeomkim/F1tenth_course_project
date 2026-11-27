# F1TENTH 최종 시연 주행 코드

> 문서 안내: **README** · [기여 규칙](CONTRIBUTING.md) · [보정](docs/calibration.md) · [맵과 레이스라인](docs/raceline.md) · [계획](docs/plan.md) · [수업 원본 안내](docs/course_starter.md)

ROS 2 Humble, Python. 2026 AI Boot Camp F1TENTH 최종 시연용 저장소다.
수업 시작 코드(`wall_follow`, `gap_follow`)에 인지 · 판단 · 제어 · 로컬라이제이션을 더했다.

**시연 트랙**: 한 바퀴 루프. 약 1/4은 바닥 노란 테이프 차선(카메라 구간), 약 3/4은 덕트 파이프 벽과
박스 장애물(라이다 구간). 점수는 완주 20점(3바퀴) + 랩타임 순위 10점이라 **완주가 먼저**다.

## 1. 폴더

```text
f1tenth_wall_gap_follow/          (colcon workspace의 src/ 안에 clone한다)
├── perception/    인지   f1_perception    카메라로 노란 테이프 차선을 찾아 중앙선을 낸다
├── planning/      판단   f1_planning      제어기 셋 중 지금 쓸 명령을 골라 /drive로 보낸다
├── control/       제어   gap_follow       LiDAR gap follow (수업 코드)
│                         wall_follow      LiDAR 벽 따라가기 (수업 코드, 시연에는 안 씀)
│                         f1_control       레이스라인 추종, 차선 추종 (Pure Pursuit)
├── localization/  로컬   f1_localization  라이다 SLAM 맵, 위치추정 launch, 카메라 테이프를 맵에 옮기기(extrinsic)
├── bringup/       실행   f1_bringup       전체 실행 launch 1개 + 차량 상수 vehicle.yaml + VESC 설정 vesc.yaml
├── resources/     맵(maps/)과 레이스라인(raceline/) 파일
├── install_scripts/  Jetson 처음 설치 스크립트
└── docs/          보정, 맵과 레이스라인 절차, 수업 원본 안내
```

패키지 안은 모두 같은 모양이다: `<패키지>/<노드>.py`(위쪽 = ROS 없는 계산 함수, 아래쪽 = 노드),
`config/<노드>.yaml`(튜닝 값), `test/`(ROS 없이 도는 테스트). 영역마다 README가 있다.

## 2. 데이터 흐름

```text
카메라 ─▶ [인지] lane_detection ─ /perception/lane_center ─┬─▶ [제어] lane_follow ───── /control/lane_drive ─────┐
LiDAR /scan ─────────────────────────────────────────────┼─▶ [제어] gap_follow ────── /control/gap_drive ──────┤
[로컬] particle_filter ─ /pf/pose/odom ──────────────────┼─▶ [제어] raceline_follow ── /control/raceline_drive ─┤
                                                         │                                                     ▼
                                    /scan + lane_center ─┴──────────────▶ [판단] drive_selector ─▶ /drive ─▶ 차
                                                                                                (실차: ackermann_mux → VESC)
```

| 토픽 | 타입 | 내는 노드 | 뜻 |
| --- | --- | --- | --- |
| `/perception/lane_center` | `nav_msgs/Path` | lane_detection | 차선 중앙선 (base_link 기준). 차선을 찾았을 때만 |
| `/odom` | `nav_msgs/Odometry` | vesc_to_odom (f1tenth_stack) | 바퀴·조향으로 계산한 차 움직임 (뒤축 기준). lane_follow 지연 보정이 쓴다. 시뮬은 `/ego_racecar/odom` |
| `/pf/pose/odom` | `nav_msgs/Odometry` | particle_filter | 맵 좌표 차 위치 (LiDAR 위치 기준). 시뮬은 `/ego_racecar/odom` |
| `/control/gap_drive` | `ackermann_msgs/AckermannDriveStamped` | reactive_node | gap follow 명령 (launch가 `/drive`를 바꿔 연결) |
| `/control/raceline_drive` | 〃 | raceline_follow | 레이스라인 명령. 쓸 수 없으면 안 낸다 |
| `/control/lane_drive` | 〃 | lane_follow | 차선 추종 명령. 차선이 보일 때만 |
| `/drive` | 〃 | drive_selector | 최종 명령 |
| `/planning/drive_mode` | `std_msgs/String` | drive_selector | 지금 쓰는 명령: gap / raceline / lane / stop |
| `/control/raceline_status` | `std_msgs/String` | raceline_follow | active / blocked / off_line / pose_stale … |

이 표의 토픽이 **영역 사이의 약속**이다. 바꾸려면 이 표와 받는 쪽 코드를 같은 PR에서 고친다.

## 3. 누가 운전하나 (판단 규칙)

| 상황 | 쓰는 명령 |
| --- | --- |
| 라이다 구간 | 레이스라인 → 쓸 수 없으면 gap follow → 둘 다 없으면 정지 |
| 카메라 구간, `camera_mode: guard` | 레이스라인. 차선 중앙에서 0.15 m 넘게 벗어나면 차선 추종, 0.05 m 안으로 돌아오면 다시 레이스라인 |
| 카메라 구간, 레이스라인이 없거나 `camera_mode: section` | 차선 추종. 차선도 없으면 정지 (벽 없는 곳에서 gap follow는 빈 공간으로 간다) |

레이스라인을 쓸 수 없는 때: 위치추정이 끊김, 레이스라인에서 0.5 m 넘게 벗어남, 경로 앞에 장애물.
카메라 구간 판단: 차 양옆 1.3 m(`wall_far_m`) 안에 벽이 없고 차선이 보이면 들어가고, 양옆에 벽이 다시 보이면 나온다.
속도 상한: 라이다 구간에서 노란 테이프가 보이면(카메라 구간 바로 앞) 속도를 `lane_ahead_speed_mps`(3.0 m/s) 이하로
자른다. 0이면 끈다. 카메라 구간 안에서는 자르지 않는다 (차선 추종 속도 그대로).
차선 추종은 중앙선이 0.2 s 넘게 안 오면(구간 출구에서 테이프가 끝날 때) 핸들을 펴고, 0.5 s 넘게 안 오면 명령을 멈춘다.
자세한 규칙은 `planning/f1_planning/f1_planning/drive_selector_node.py` 맨 위.

## 4. 설치와 빌드

```bash
mkdir -p ~/wall_follow/src && cd ~/wall_follow/src
git clone https://github.com/sinbeomkim/F1tenth_course_project.git f1tenth_wall_gap_follow
cd ~/wall_follow
source /opt/ros/humble/setup.bash          # zsh면 setup.zsh
colcon build --symlink-install
source install/setup.bash                  # 새 터미널마다
```

- 위치추정(`particle_filter`)과 차량 드라이버(`f1tenth_stack`, VESC, `ackermann_mux`)는 F1TENTH 공식 스택(`~/f1tenth_ws`)에 있다.
  그 워크스페이스도 `source` 해야 한다.
- 시뮬레이터는 `~/f1sim_C`(f1tenth_gym_ros). 엔진(`cpp_backend.cpp`)을 고치면 `cd ~/f1sim_C && python3 setup.py build_ext --inplace`
  후 시뮬을 다시 켜야 반영된다.
- 엔진의 바퀴 반지름 `R_WHEEL`은 **0.0525 m**로 둔다 (실차 바퀴 지름 10.5 cm, 2026-11-17). 수업 슬라이드 값 0.01이면
  최고 속도가 약 3 m/s로 묶여 실차와 다르게 달린다.
- Jetson 처음 설치: `bash install_scripts/jetson_setup.sh` (Jetson에서만 돈다).
- **차마다 `ROS_DOMAIN_ID`를 다르게 둔다.** 같은 와이파이에서 번호가 같으면 다른 차의 토픽이 섞여서, 다른 팀의 `/drive`가
  우리 차를 움직일 수 있다 (수업 `drive_node`가 `/drive` 발행자 수를 검사하는 이유). Jetson과 우리 노트북의 `~/.bashrc`에
  같은 번호를 넣고 새 터미널을 연다: `export ROS_DOMAIN_ID=<번호>` (0~101). 우리 차 번호: `TODO(김신범)`, 다른 팀과 겹치지 않게 정한다.
  노트북에서 `rviz2`로 차의 토픽을 볼 때도 이 번호가 같아야 한다.
- **카메라 영상이 노드 사이에서 빠지지 않게** Jetson과 노트북 모두 ROS를 띄우는 터미널에서 아래를 둔다 (`~/.bashrc`, zsh면 `~/.zshrc`).
  기본 설정에서는 1920×1200 영상이 같은 컴퓨터 안에서도 UDP 조각으로 가다 버려진다 (2026-11-21 측정: 실차 bayer 37 Hz 20%,
  시뮬 bgr8 40% 손실, 연속 최대 0.5초 → 차선 추종이 끊김). 이 설정으로 0%다. 이유와 숫자는 그 xml 머리말.
  ```bash
  export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/wall_follow/src/f1tenth_wall_gap_follow/bringup/f1_bringup/config/fastdds_large_images.xml
  ```

## 5. 실행

**시뮬레이터**

```bash
ros2 launch f1tenth_gym_ros gym_bridge_launch.py                           # 터미널 1
ros2 launch f1_bringup race.launch.py mode:=sim                            # 터미널 2: gap follow만
ros2 launch f1_bringup race.launch.py mode:=sim raceline_csv:=/절대/경로/track.csv   # 레이스라인까지
ros2 launch f1_bringup race.launch.py mode:=sim camera:=true \
    sim_floor:=$HOME/wall_follow/src/f1tenth_wall_gap_follow/resources/maps/sim/demo_track_floor.yaml   # 가상 카메라로 카메라 구간까지

# 위를 한 번에: 시뮬 + RViz + 주행(가상 카메라) + 기록기 + 중앙선 Hz + 카메라 화면 (터미널 하나)
ros2 launch f1_bringup sim_test.launch.py            # Ctrl+C 한 번으로 끝. 기록은 ~/sim_runs/run_<날짜_시간>.csv
python3 ~/wall_follow/src/f1tenth_wall_gap_follow/resources/maps/sim/analyze_run.py ~/sim_runs/<기록>.csv   # 요약
```

- 시연 트랙 모양 시뮬 맵: `resources/maps/sim/` (`make_demo_track.py`로 만든다, 크기는 가정값).
  벽은 바닥에 눕힌 지름 0.30 m 덕트(12인치 가정, LiDAR 평면 0.174 m와 카메라 0.24 m보다 높다). 통로 폭 1.6 m는 덕트 안쪽 면 사이. 시뮬이 이 맵을 쓰려면
  `~/f1sim_C/f1tenth_gym_ros/config/sim.yaml`의 `map_path`를 그 폴더의 `demo_track`(확장자 없이 절대 경로)로 둔다.
- `camera:=true`는 시뮬에서 가상 카메라(`f1_perception` `sim_camera_node`)가 바닥 그림으로 영상을 만들고,
  실차와 같은 `lane_detection`(HSV)이 그 영상을 받는다. `sim_floor`는 시뮬 맵과 같은 트랙의 `*_floor.yaml`이어야 한다.

**실차** (Jetson에 SSH로 붙어서, 터미널을 따로 연다)

```bash
# 터미널 1: 차량 드라이버 전체 (조이스틱, mux, VESC, odom, LiDAR, base_link→laser TF)
f110

# 터미널 2~4는 먼저 환경을 불러온다
source ~/f1tenth_ws/install/setup.bash && source ~/wall_follow/install/setup.bash

# 터미널 2: 카메라 (camera:=true로 달릴 때만). 시리얼은 카메라 라벨에 있다. 따옴표는 그대로 둔다
ros2 launch spinnaker_camera_driver driver_node.launch.py camera_type:=blackfly_s serial:="'<카메라 시리얼>'"
ros2 topic hz /flir_camera/image_raw       # 다른 터미널에서 영상이 나오는지 (약 21 Hz, 2026-11-27 설정)

# 터미널 3: 위치추정 (레이스라인을 쓸 때만. RViz에서 2D Pose Estimate)
ros2 launch f1_localization localize.launch.py map:=/절대/경로/resources/maps/track.yaml

# 터미널 4: 주행. 처음엔 gap follow만
ros2 launch f1_bringup race.launch.py mode:=car
ros2 launch f1_bringup race.launch.py mode:=car \
    raceline_csv:=/절대/경로/resources/raceline/track.csv camera:=true     # 레이스라인 + 카메라까지
```

**조이스틱**: **RB를 누르고 있는 동안만** 자율 명령(`/drive`)이 차에 간다. 떼면 선다. LB를 누르고 있으면 수동 주행이고,
아무것도 안 누르면 정지다. 수동 주행만 할 때는 터미널 1(`f110`)만 띄운다.

- `f110`은 Jetson `.bashrc`의 alias다: `cd ~/f1tenth_ws` → `source install/setup.bash` → `ros2 launch f1tenth_stack bringup_launch.py`.
  실행 뒤 그 터미널의 현재 폴더가 `~/f1tenth_ws`로 바뀐다.
- VESC 설정(조향·속도·odom 보정값)은 이 저장소의 `bringup/f1_bringup/config/vesc.yaml`이다. 빌드 없이 f110에 넘긴다
  ([docs/calibration.md](docs/calibration.md) 1.4): `f110 vesc_config:=$HOME/F1tenth_course_project/bringup/f1_bringup/config/vesc.yaml`.
  옵션 없이 띄우면 f1tenth_system 설치본의 다른 값을 쓴다. 설치본은 고치지 않는다.
- SSH 한 줄로 실행할 때는 `ssh -t <사용자>@<차 IP> 'bash -ic f110'`. alias는 대화형 셸에서만 불러와진다.
- 처음 주행 전에 `ros2 topic info /drive`의 Publisher count가 1(drive_selector)인지 본다. 2 이상이면 `/drive`를 내는 노드가 또 있다.

`race.launch.py` 인자: `mode`(sim|car, 필수), `raceline_csv`(비우면 레이스라인 없음), `camera`(true|false, 카메라 보정 전에는 false),
`camera_mode`(guard|section), `image_topic`(기본 `/flir_camera/image_raw`),
`gap_speed`(gap follow 속도를 이 값 [m/s]로 고정. 비우면 1.7~4.5. 실차 첫 주행용, 예: `gap_speed:=2.0`).
지금 누가 운전하는지는 `ros2 topic echo /planning/drive_mode`로 본다.

**bag 녹화** (나중에 차 없이 다시 보고 튜닝하려고. 수업 IRCV 3주차 방식)

```bash
ros2 bag record -o ~/bags/<이름> \
    --qos-profile-overrides-path ~/wall_follow/src/f1tenth_wall_gap_follow/bringup/f1_bringup/config/recording_qos.yaml \
    /flir_camera/image_raw /flir_camera/camera_info /tf_static \
    /scan /pf/pose/odom /drive /planning/drive_mode /perception/lane_center /sensors/core /sensors/imu/raw
```

- 출발 전 곧은 구간에서 두 테이프가 다 보이게 **3초 이상 세워 둔다** (카메라 pitch·높이 추정, 자이로 영점에 쓴다).
- `/tf_static`, `camera_info`도 같이 녹화해야 나중에 어떤 장착값·내부값이었는지 안다.
- 카메라 영상(1920×1200, 21 fps)이 들어가면 **1분에 약 3 GB**다. Jetson 남은 용량을 먼저 본다 (`df -h ~`).
- 어떤 코드로 녹화했는지 알 수 있게 [기여 규칙](CONTRIBUTING.md) 6장의 `field/` 태그를 같이 적는다.

수업 코드만 따로 돌릴 때는 예전처럼 `ros2 run gap_follow reactive_node.py` (바로 `/drive`로 낸다).

## 6. 시연 준비 순서

1. 조향 보정 → [docs/calibration.md](docs/calibration.md) 1장
2. 카메라 장착, 내부값·extrinsic 보정, 노란색(HSV) 범위 → 같은 문서 2~3장
3. 맵 만들기: 라이다 SLAM 맵 → 카메라 테이프를 extrinsic으로 맵에 옮기기 → [docs/raceline.md](docs/raceline.md) 1~2장
4. 레이스라인 계산 (`~/Raceline-Optimization`) → 같은 문서 3장
5. 시뮬에서 확인 → 실차 저속(`speed_scale` 낮게) → 속도 올리기

## 7. 테스트

```bash
cd ~/wall_follow
colcon test --packages-select f1_perception f1_planning f1_control f1_localization
colcon test-result --verbose
python3 src/f1tenth_wall_gap_follow/control/gap_follow/test/sim_regression.py   # gap follow를 고쳤을 때 (시뮬 회귀)
```

`colcon test`가 `No module named '_pytest.scope'`로 실패하는 PC는 `~/.local`의 pytest 플러그인 충돌이다.
`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 colcon test ...`로 돌린다.

## 8. 담당

| 맡은 일 | 고치는 곳 | 담당 |
| --- | --- | --- |
| 인지: 카메라 차선 검출 | `perception/` | 조예은 |
| 판단: 주행 방식 선택, 레이스라인 계산 | `planning/`, `resources/raceline/` | 김신범 |
| 제어: gap follow, 차선·레이스라인 추종 | `control/` | 김나원 |
| 로컬라이제이션: SLAM 맵, 테이프 맵, particle filter | `localization/`, `resources/maps/` | 김민재 |
| 실행·차량 상수, 문서, 설정 | `bringup/`, `docs/`, `install_scripts/` | 김신범 |
| 조향·VESC 보정 | `bringup/f1_bringup/config/vesc.yaml` | 김민재 |
| 샤시 설계·3D 프린트·모터 장착 | 차량 | 김나원 |
| 카메라–LiDAR 보정 (내부값, extrinsic) | `camera_info.yaml`, `vehicle.yaml` | 조예은, 김신범 |

**할 일 순서와 끝 기준은 [docs/plan.md](docs/plan.md)에 있다.**

각자 자기 영역 폴더만 고친다. 다른 영역 폴더나 2장 토픽 표를 바꿔야 하면 PR에 그 영역 담당을 적는다.
`main`에는 김신범만 합친다 ([기여 규칙](CONTRIBUTING.md) 3장).

## 9. 작업 시작하기 (브랜치 만들기)

영역 브랜치를 미리 만들어 두지 않는다. **일 하나마다 `main`에서 브랜치를 새로 만들고, 합쳐지면 지운다.**
브랜치 이름은 `<영역>/<무엇을>`이다 (예: `perception/hsv-range`, `control/steer-limit`). 규칙은 [기여 규칙](CONTRIBUTING.md) 1장.

**처음 한 번**

```bash
git config --global user.name "이름"                  # 커밋에 남을 이름
git config --global user.email "GitHub에 등록한 이메일"
mkdir -p ~/wall_follow/src && cd ~/wall_follow/src
git clone https://github.com/sinbeomkim/F1tenth_course_project.git f1tenth_wall_gap_follow    # 그다음 4장 빌드
```

Private 저장소라 GitHub 초대를 수락해야 clone·push가 된다. push할 때 GitHub는 비밀번호를 받지 않는다.
SSH 키를 GitHub에 등록했으면 `git@github.com:sinbeomkim/F1tenth_course_project.git` 주소로 clone하고,
HTTPS 주소를 쓸 때는 비밀번호 칸에 Personal access token을 넣는다.

**일 하나 할 때마다**

```bash
cd ~/wall_follow/src/f1tenth_wall_gap_follow
git switch main && git pull                          # 1. 최신 main에서 출발
git switch -c perception/hsv-range                   # 2. 내 브랜치 만들기 (처음 한 번만 -c)
# ... 고치고, 빌드하고, 테스트 (4장, 7장) ...
git add <고친 파일> && git commit -m "perception: widen yellow HSV range for lobby lights"   # 3. 커밋 (여러 번 해도 된다)
git push -u origin perception/hsv-range              # 4. GitHub에 올리기 (두 번째부터는 git push)
```

5. GitHub 저장소 페이지에 뜨는 **Compare & pull request**를 눌러 PR을 연다 (base: `main`). 템플릿 칸을 채운다.
6. 김신범이 확인하고 **Squash and merge** 한다. 고칠 점이 달리면 같은 브랜치에서 고쳐 다시 `git push` 하면 PR에 붙는다.
7. 합쳐지면 정리한다: `git switch main && git pull && git branch -D perception/hsv-range`
   (squash merge라서 git은 이 브랜치를 "안 합쳐짐"으로 본다. 그래서 `-d`가 아니라 `-D`다. GitHub의 브랜치는 김신범이 merge할 때 지운다)

PR을 열어 둔 사이에 `main`이 바뀌어 충돌이 나면: `git switch perception/hsv-range && git merge main` → 충돌 파일 고치기 → `git add` → `git commit` → `git push`.

## 10. 현재 상태 (2026-11-14)

- 확인함: 단위 테스트 24개. 가짜 입력으로 ROS 연결 점검(레이스라인 → 위치 끊김 시 gap follow → 카메라 구간에서 벗어나면 차선 추종 → 중앙 복귀 시 레이스라인, 테이프 맵 칠하기).
- 확인 안 함: 실차, 카메라(아직 미장착), 실제 레이스라인 생성, 시연장 값(차선 폭, 통로 폭).
- 알려진 문제: 시뮬 엔진에 동력계 설정이 들어간 뒤 gap follow 주행이 안 된다는 보고가 있다 (10월 초 튜닝은 그 전 엔진 기준). 제어 담당 확인 필요.

## 11. 라이선스와 출처

수업 시작 코드는 MIT License로 배포된 F1TENTH Lab 3, Lab 4 템플릿을 기반으로 2026 AI Boot Camp가 수정한 것이다.
자세한 내용은 [LICENSE](LICENSE). 레이스라인 계산 도구(TUMFTM global_racetrajectory_optimization, CL2-UWaterloo
Raceline-Optimization)는 이 저장소에 포함하지 않는다.
