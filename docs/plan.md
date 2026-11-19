# 차가 달리기까지 (영역별 계획)

> 문서 안내: [README](../README.md) · [기여 규칙](../CONTRIBUTING.md) · [보정](calibration.md) · [맵과 레이스라인](raceline.md) · **계획**

점수는 완주 20점 + 랩타임 10점이라 **3바퀴 완주가 먼저**다. 그래서 레이스라인 없이
gap follow + 차선 추종으로 완주하는 3단계를 먼저 끝내고, 맵과 레이스라인(4~5단계)은 그 위에 얹는다.

일마다 **끝 기준**을 적었다. 끝 기준을 확인했으면 PR 템플릿의 "확인한 것"에 그대로 적는다.
남한테 넘길 값이 있는 일은 **넘길 것**에 받는 사람을 적었다.

## 1. 단계

```text
1 차가 굴러간다 ──▶ 2 라이다 구간 자율 ──▶ 3 한 바퀴 전체 완주 (20점 가능)
      │                                           │
      └──────▶ 4 맵 + 위치추정 ────────────────────┴──▶ 5 레이스라인 (랩타임)
```

| 단계 | 끝나면 되는 것 | 누가 | 먼저 필요한 것 |
| --- | --- | --- | --- |
| 1 차가 굴러간다 | 조이스틱 LB 수동 주행에서 앞뒤·좌우가 명령대로 가고 직진이 곧다. 시연 모터를 달았고 샤시가 확정됐다 | 김민재 (조향·VESC), 김나원 (샤시·모터) | 없음 |
| 2 라이다 구간 자율 | `race.launch.py mode:=car`(gap follow만)로 파이프·박스 구간을 부딪히지 않고 돈다 | 김나원, 김신범 | 1 |
| 3 한 바퀴 전체 완주 | `camera:=true`로 카메라 구간에서 차선 추종으로 바뀌었다가 돌아온다. **3바퀴 연속** | 조예은, 김나원, 김신범 | 2, 2.3 카메라–LiDAR 보정 |
| 4 맵 + 위치추정 | 시연장 SLAM 맵이 있고, particle filter가 3바퀴 내내 맵에 붙어 있다 | 김민재 | 1 (2·3과 같이 진행) |
| 5 레이스라인 | `raceline_csv:=`로 3바퀴, 3단계보다 랩타임이 빠르다 | 김신범, 김나원, 김민재 | 3, 4 |

**순서에서 꼭 지킬 것**

- 샤시·카메라 마운트·LiDAR 위치가 **확정된 뒤** 카메라 보정을 한다. 그 뒤에 움직이면 extrinsic과 테이프 맵을 다시 한다.
- 조향 보정이 끝나야 gap follow 조향 값과 레이스라인 `curvlim`이 정해진다.
- 시연장 맵, HSV, 차선 폭, 통로 폭은 시연장에서만 잴 수 있다. 시연장에 들어갈 수 있는 날을 미리 알아 둔다.
- 실차에서 돌린 커밋에는 `field/<날짜>` 태그를 붙인다 ([기여 규칙](../CONTRIBUTING.md) 6장).

## 2. 차량 (하드웨어·보정)

### 2.1 조향·VESC — 김민재

절차: [calibration.md](calibration.md) 1장.

1. **직진**: 2026-11-17에 찾은 offset 0.53485는 Jetson `~/vesc_cal.yaml`에만 있다.
   `~/f1tenth_ws/src/.../vesc.yaml`로 옮기고 `colcon build --packages-select f1tenth_stack`.
2. **끝 범위와 최대 조향각**: `servo_min/max`를 기계적 끝 직전까지 넓히고, 좌우 최대 조향 원 지름으로 `δ_left`, `δ_right`, gain을 구한다.
3. **전진 방향**: 11-17에 `+speed`에서 뒤로 갔다. VESC Tool의 Invert Motor Direction이 의심되지만 확인 안 됐다.
4. **시연 모터**: 김나원이 모터를 바꾸면 VESC Tool에서 모터 설정(motor detection)을 다시 한다.

끝 기준: 조향 0으로 3 m 직진할 때 옆으로 10 cm 안에서 간다. `speed: 1.0`에 앞으로 간다. 최대 조향에서 서보가 웅 소리를 내지 않는다.
넘길 것: `vesc.yaml` 네 값(gain, offset, servo_min, servo_max)과 `δ_left`, `δ_right` → 김나원(제어 PR), 김신범(레이스라인 `curvlim`).

### 2.2 샤시·3D 프린트·모터 장착 — 김나원

1. 시연 모터를 단다 (수업에서 잰 두 모터 중 하나, 기본 모터는 안 된다). 달았으면 김민재에게 알린다 (2.1의 4번).
2. 부품 인쇄·조립. 만들 부품 목록: `TODO(김나원)`.
3. 확정되면 줄자로 잰다: 차폭, 뒷바퀴 축 중심 → LiDAR 거리. `vehicle.yaml`의 `car_width_m`, `lidar_x_m`에 날짜와 함께 넣는다
   (PR `bringup/vehicle-measure`). LiDAR 거리가 바뀌면 f1tenth_stack bringup의 base_link→laser TF(지금 0.27)도 맞춘다.

끝 기준: "이제 마운트를 안 바꾼다"고 팀에 알렸다 (2.3 시작 신호). `vehicle.yaml`에 `확인 필요`가 없다.

### 2.3 카메라–LiDAR 보정 — 조예은, 김신범

LiDAR가 차의 어디에 있는지는 `vehicle.yaml`(`lidar_x_m`)로 안다. 그래서 카메라의 차 기준 자세(extrinsic)를 구하면
카메라와 LiDAR의 관계도 정해진다. 절차: [calibration.md](calibration.md) 2장.

1. 내부값을 우리 카메라로 다시 재서 `perception/f1_perception/config/camera_info.yaml`을 덮어쓴다 (조예은).
2. 빠른 pitch·높이 추정 (IRCV 3주차 방식)으로 임시값을 만든다. 도구는 `f1_perception`에 넣는다 (조예은).
3. 바닥 점 4개 이상을 붙이고 줄자로 잰다 (둘이 같이). `solvePnP` 도구로 x, y, z, roll, pitch, yaw를 구한다 (도구 조예은).
   값은 `vehicle.yaml`에 넣는다 (김신범, bringup PR).
4. 확인 (둘이 같이):
   - calibration.md 2장 4번: 차선 가운데서 `lane_center`의 y가 0 근처, 차를 옆으로 10 cm 옮기면 y가 0.1 근처.
   - 박스 하나를 차 앞 1 m에 두고, 바닥에 닿은 모서리를 카메라 투영(3장 4번 코드)과 `/scan` 점으로 각각 base_link 좌표로 구한다. 5 cm 안에서 맞는다.

끝 기준: `vehicle.yaml`에 카메라 extrinsic 여섯 값이 날짜와 함께 있다. 줄자로 잰 카메라 높이와 계산한 z가 2 cm 안이다. 4번 두 확인을 통과했다.

## 3. 인지 (perception) — 조예은

입력 `/flir_camera/image_raw` → 출력 `/perception/lane_center`. 받는 쪽: 제어 `lane_follow`(김나원), 판단 `drive_selector`(김신범).

1. **영상 확인**: Jetson에서 카메라 드라이버를 띄운다 (README 5장).
   끝 기준: `ros2 topic hz /flir_camera/image_raw`가 약 37 Hz. 직선·커브에서 10초씩 bag을 녹화해 팀에 공유했다.
2. **임시로 노드 띄우기**: 3단계를 빨리 시작하려고 먼저 호모그래피(`calib_pixels`, `calib_ground`)를 채운다 (calibration.md 2장 "임시").
   끝 기준: `camera:=true`로 노드가 뜨고 calibration.md 2장 4번 확인을 통과한다.
3. **HSV**: 실습실 값으로 시작해 시연장 조명에서 다시 맞춘다 (calibration.md 3장).
   끝 기준: 시연장에서 시간대를 달리해 찍은 사진 3장 이상에서 `check_mask`가 테이프만 칠한다. 주황 박스와 바닥 반사는 안 칠한다.
4. **extrinsic 투영으로 바꾸기**: `lane_detection_node`의 바닥 좌표 계산을 호모그래피에서 내부값(`camera_info.yaml`) + extrinsic(`vehicle.yaml`)으로 바꾼다.
   끝 기준: 기존 테스트(직선, 커브, 한쪽 선만)가 통과한다. 투영 계산에 테스트를 하나 더 붙인다. 2번과 같은 확인을 통과한다.
5. **중앙선 점 고르기**: "앞 X m"가 아니라 "중앙선을 따라 거리 d m"로 고른다 (급커브에서 중앙선이 X까지 닿지 않는다).
   끝 기준: 급커브 가짜 화면 테스트가 통과한다.
6. 시연장에서 두 테이프 **중심 사이** 간격을 줄자로 잰다 → `lane_detection.yaml`의 `lane_width_m`.
7. 3번 HSV가 시연장에서 끝내 안 될 때만: `yellow_mask` 함수를 YOLO-seg로 바꾼다. 뒤 단계는 그대로 둔다.

## 4. 판단 (planning) — 김신범

### 4.1 주행 방식 선택 (`drive_selector`)

1. **시연장 값**: `wall_far_m`(파이프 통로 폭의 절반보다 크게), `guard_enter_m`/`guard_exit_m`(잰 차선 폭에 맞춤). calibration.md 4장 표.
2. **bag으로 확인**: 한 바퀴 bag에서 `/scan`과 카메라 토픽만 재생하면서 `race.launch.py mode:=car camera:=true`를 돌린다.
   끝 기준: `/planning/drive_mode`가 한 바퀴에 카메라 구간 입구와 출구에서만 바뀐다 (들어감 1번, 나옴 1번, 깜빡임 없음).
3. **실차 3단계**: 레이스라인이 없으면 카메라 구간 전체를 차선 추종이 맡고, 차선을 놓치면 정지한다.
   끝 기준: 3바퀴 동안 `drive_mode`가 `stop`으로 떨어지지 않는다.

### 4.2 레이스라인 계산

절차: [raceline.md](raceline.md) 3장. 시연장 맵이 나오기 전에 **시뮬 맵으로 처음부터 끝까지 한 번 돌려 본다.**

1. conda 환경을 만들고 `map_converter.ipynb`의 입력 형식과 출력 열을 확인해 raceline.md의 `확인 필요`를 지운다.
2. 차량 값: `curvlim`(2.1에서 받은 δ로), `width_opt` 0.6 이상, `ggv.csv`는 처음엔 낮게.
3. 테이프 맵(6장 4번)으로 계산 → `resources/raceline/track.csv`.
4. 시뮬 확인: f1tenth_gym_ros `config/sim.yaml`의 `map_path`, `map_img_ext`를 track 맵으로 바꾸고 `race.launch.py mode:=sim raceline_csv:=...`.
   끝 기준: 시뮬 3바퀴 무충돌. RViz에서 `/control/raceline_path`가 트랙 위에 놓인다. `/control/raceline_status`가 거의 `active`다.

### 4.3 실행·문서

- README 4장 `ROS_DOMAIN_ID`(우리 차 번호)를 정한다.
- `vehicle.yaml` 실측 PR(2.2, 2.3)을 합친다.
- README 10장 "현재 상태"를 갱신한다 (지금 11-14 기준).

## 5. 제어 (control) — 김나원

1. **시뮬 기준선 다시 잡기**: 11-17에 엔진 바퀴 반지름을 0.0525로 바꿨다. 그 전 회귀 결과는 약 3 m/s 상한 아래에서 나온 것이라 비교할 수 없다.
   `sim_regression.py`(obstacle, sim_map)를 다시 돌린다. README 10장의 "gap follow 주행이 안 된다" 보고도 확인한다
   (11-14에 오래된 엔진 빌드를 다시 빌드해 고쳤을 가능성이 크다).
   끝 기준: 충돌 수와 평균 속도를 PR에 적었고, 10장 보고를 닫거나 원인을 적었다.
2. **조향 값 반영** (2.1 값을 받은 뒤): `reactive_node.py`의 네 값, `wall_follow_node.py`의 좌우 최대 조향 (calibration.md 1장 5번).
   끝 기준: 같은 PR에 `sim_regression.py` 결과를 적었다.
3. **실차 gap follow (2단계)**: `race.launch.py mode:=car`. 시연 모터로 바꾼 뒤 `min_speed`(지금 1.7, "이보다 느리면 덜컹")를 다시 확인한다.
   끝 기준: 파이프·박스 구간 3바퀴 무충돌. 그때의 `max_speed`와 평균 속도를 PR에 적고 `field/` 태그를 붙였다.
4. **차선 추종 (3단계)**: `lane_follow.yaml`의 `lookahead_m`(인지의 `view_min_m`~`view_max_m` 안), `speed_mps`.
   끝 기준: 카메라 구간을 테이프를 밟지 않고 3번 연속 지난다.
5. **레이스라인 추종 (5단계)**: `raceline_follow.yaml`의 `speed_scale` 0.4부터 올린다. 흔들리면 `lookahead_time_s`를 늘린다.
   끝 기준: 3바퀴 무충돌, 랩타임이 3단계보다 빠르다. `blocked`가 장애물 앞에서만 뜬다.

## 6. 로컬라이제이션 — 김민재

1. **연습**: 실습실에서 raceline.md 1장(SLAM 맵)과 `localize.launch.py`를 처음부터 끝까지 한 번 해 본다.
2. **bag 녹화 목록**: particle filter는 `/scan`과 `/odom`을 받고, slam_toolbox는 TF도 쓴다. README 5장 녹화 목록에는 `/odom`과 `/tf`가 없어서
   지금 bag으로는 위치추정을 다시 돌릴 수 없다. 넣어서 bag 재생으로 위치추정이 도는지 확인하고 README를 고친다.
3. **시연장 SLAM 맵** → `resources/maps/track.yaml`.
   끝 기준: 루프가 닫혔고, 벽이 두 겹으로 찍힌 곳이 없다.
4. **테이프 맵** (raceline.md 2장, 2.3 보정 뒤) → `resources/maps/track_tape.yaml`.
   끝 기준: 카메라 구간의 두 테이프가 파이프 끝과 이어진다. 넘길 것: 김신범 (4.2 레이스라인).
5. **particle filter 튜닝**: 설정은 `~/f1tenth_ws`의 `particle_filter/config/localize.yaml`이라 이 저장소에 없다. 바꾼 값은 PR 설명에 적는다.
   끝 기준: RViz에서 `/scan`이 맵 벽에 겹친 채로 3바퀴 간다. 벽이 없는 카메라 구간을 지난 뒤에도 다시 겹친다.
   `ros2 topic hz /pf/pose/odom`가 끊기지 않는다 (`raceline_follow`는 위치가 0.3 s 넘게 안 오면 멈춘다).
   카메라 구간에서 끝내 위치가 흐르면 김신범에게 알린다 (`camera_mode: section`으로 카메라 구간을 카메라에 맡긴다).
