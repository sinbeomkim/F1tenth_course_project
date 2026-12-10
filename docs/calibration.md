# 보정

> 문서 안내: [README](../README.md) · [기여 규칙](../CONTRIBUTING.md) · **보정** · [계획](plan.md)

실차에서 한 번씩 재야 하는 값이다. 잰 값은 yaml 주석에 날짜와 함께 적는다.

## 1. 조향과 odom (VESC 설정)

이 장만 보고 조향 보정과 odom 보정을 처음부터 끝까지 할 수 있게 썼다. **1.6의 단계를 위에서부터 순서대로** 한다.
뒤 단계가 앞 단계에서 잰 값을 쓴다. 잰 값은 그때그때 1.9 기록표에 적는다.

### 1.1 무엇을 맞추나

조향 서보와 모터는 VESC가 움직인다. 우리 명령(`/drive`)을 VESC 값으로 바꾸는 식과 odom 계산식이 모두
**이 저장소의 `bringup/f1_bringup/config/vesc.yaml` 한 파일**의 값을 쓴다.
f110을 띄울 때 `vesc_config:=`로 이 파일을 넘긴다 (1.4). f1tenth_system 안의 `vesc.yaml`(설치본)은 쓰지도 고치지도 않는다.

```text
명령 → VESC (ackermann_to_vesc 노드)
  servo [0~1] = steering_angle_to_servo_gain × steering_angle [rad] + steering_angle_to_servo_offset
                → vesc_driver가 [servo_min, servo_max]로 자른다 (= 좌우 최대 조향)
  ERPM        = speed_to_erpm_gain × speed [m/s]

VESC → odom (vesc_to_odom 노드, /odom)
  속도      = 모터 ERPM / speed_to_erpm_gain
  조향각    = (servo 명령 − offset) / gain
  회전 속도 = 속도 × tan(조향각) / wheelbase
```

| 값 (`vesc.yaml`) | 뜻 | 출고값 | 맞추는 단계 |
| --- | --- | --- | --- |
| `steering_angle_to_servo_offset` | 직진일 때 서보 위치 | 0.5304 | 4 |
| `speed_to_erpm_gain` | 속도 ↔ 모터 회전수. 부호가 전진 방향 | 4614.0 | 3 (부호), 5 (크기) |
| `servo_min` / `servo_max` | 서보를 자르는 범위. gain이 음수라 `servo_min`이 왼쪽 끝 | 0.15 / 0.85 | 6 |
| `steering_angle_to_servo_gain` | rad → 서보. 음수라 서보 값이 작을수록 왼쪽 | −1.2135 | 8 |
| `vesc_to_odom_node` → `wheelbase` | odom 회전 계산에 쓰는 축거 | 0.25 | 9 |

- 출고값은 다른 차 기준이다. 최대 조향이 왼쪽 0.313 rad, 오른쪽 0.263 rad로 좌우가 다르고 직진도 보장되지 않는다.
- odom `wheelbase` 0.25는 실제 축거(약 0.33)보다 작아서 odom 회전량이 약 30% 크게 나온다.
- **odom 보정**은 5단계(거리), 9단계(축거), 10단계(확인)다. 조향 값(gain, offset)도 odom 회전 계산에 들어가므로 같이 맞춰진다.
  odom은 카메라 구간 차선 추종의 지연 보정이 쓴다.

### 1.2 용어

- **서보 값**: 0~1. VESC가 조향 서보에 보내는 위치다. 0.5 근처가 가운데다.
- **`steering_angle`**: 우리 명령의 조향각 [rad]. +는 왼쪽, −는 오른쪽, 0은 직진. **서보 값이 아니다.**
- **ERPM**: 모터의 전기 회전수 = 속도 [m/s] × `speed_to_erpm_gain`.
- **odom (`/odom`)**: 모터 회전과 조향 명령만으로 계산한 차의 위치·방향. 시간이 지나면 오차가 쌓인다.
- **RB / LB**: 조이스틱 버튼. **RB를 누르고 있는 동안만** `/drive` 명령이 차에 간다. LB를 누르고 있으면 수동 주행. 떼면 선다.
- **받침대**: 차 밑에 박스 등을 받쳐 바퀴가 바닥에서 뜬 상태. 바퀴가 돌아도 차가 안 간다.

### 1.3 준비

- 장소: 평평한 바닥 3 m × 3 m 이상(최대 조향 원 지름이 2~3 m) + 5 m 직선.
- 준비물: 받침대, 줄자(5 m 이상), 마스킹 테이프, 완충 배터리, 차를 잡아 줄 사람 한 명.
- 노트북에서 Jetson에 SSH로 들어간다. **이 장의 명령은 모두 Jetson에서 친다.** 노트북에는 `f110`이 없다. 값은 노트북에서도 이 저장소의 `vesc.yaml`로 볼 수 있다.

### 1.4 터미널과 설정 파일

설정 파일은 이 저장소의 `bringup/f1_bringup/config/vesc.yaml`이다. f110에 이 파일을 넘기면 빌드 없이 바로 쓴다.
Jetson에서 이 저장소는 `~/F1tenth_course_project`에 있다 (다른 곳에 clone했다면 아래 경로를 바꾼다).

```bash
cd ~/F1tenth_course_project && git pull   # 시작 전에 최신 값을 받는다
```

값은 `nano ~/F1tenth_course_project/bringup/f1_bringup/config/vesc.yaml`로 고친다. **고친 뒤에는 터미널 1의 `f110`을 Ctrl+C로 끄고 다시 띄워야 반영된다.**
바꾼 값은 1.9 기록표와 같이 커밋한다. Jetson의 `~/vesc_cal.yaml`은 이 파일을 가리키는 링크라서 예전 명령도 같은 파일을 쓴다.

| 터미널 | 띄우는 것 |
| --- | --- |
| 1 | `f110 vesc_config:=$HOME/F1tenth_course_project/bringup/f1_bringup/config/vesc.yaml` (드라이버. 계속 켜 둔다) |
| 2 | 명령 보내기 (1.5의 `ros2 topic pub`) |
| 3 | 확인 (`ros2 topic echo`, `ros2 param get`) |
| 4 | odom 노드 (10단계와 주행 때. 계속 켜 둔다): `source ~/f1tenth_ws/install/setup.bash && python3 ~/F1tenth_course_project/localization/f1_localization/f1_localization/vesc_odom_node.py --ros-args --params-file ~/F1tenth_course_project/bringup/f1_bringup/config/vesc.yaml` |

터미널 2, 3은 먼저 `source ~/f1tenth_ws/install/setup.bash`를 한다. `race.launch.py`는 띄우지 않는다.
시작할 때 지금 쓰는 값이 파일과 같은지 본다:

```bash
ros2 param get /ackermann_to_vesc_node steering_angle_to_servo_offset   # vesc.yaml 값과 같아야 한다
ros2 topic info /drive                    # 터미널 2 명령을 띄운 뒤 Publisher count: 1
```

### 1.5 명령 모음

```bash
# 조향·속도 명령 (터미널 2). RB를 누르고 있는 동안만 적용, 떼면 선다.
# 값을 바꿀 때는 Ctrl+C로 끄고 숫자만 고쳐 다시 띄운다
ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped "{drive: {steering_angle: 0.0, speed: 0.0}}"

# 확인 (터미널 3)
ros2 topic echo /commands/servo/position --once        # 서보에 실제로 가는 값. RB를 누른 채로
ros2 topic echo /odom --field pose.pose.position --once  # odom 위치
ros2 topic echo /odom --field twist.twist.linear.x       # odom 속도
```

- `steering_angle`에는 **조향각(rad)**을 넣는다. 0.53 같은 서보 값을 넣으면 왼쪽 끝까지 꺾인다
  (−1.2135 × 0.53 + 0.53 = −0.11 → 0.15로 잘림).
- 명령이 끊기면 서보는 **마지막 위치에 그대로 있다.** 바퀴 방향은 항상 명령을 띄우고 RB를 누른 채로 본다.
- `ros2 topic echo`가 아무것도 안 내고 멈춰 있으면 그 토픽이 지금 안 나오는 것이다. 명령을 띄우고 RB를 누른 채로 다시 본다.
- 서보에 직접 보내는 명령도 있다: `ros2 topic pub -r 20 /commands/servo/position std_msgs/msg/Float64 "{data: 0.53485}"`.
  gain·offset을 거치지 않고 **RB 없이 바로** 서보가 움직이며, 모터는 돌지 않는다(주행 안 함).
  가운데를 눈으로 찾을 때만 쓰고, `/drive` 명령과 동시에 띄우지 않는다.
- 입력기가 한글이면 토픽 이름에 한글이 섞여 에러가 난다(`/drivㅕㅇe`). 영문으로 바꾸고 친다.

### 1.6 순서

| 단계 | 어디서 | 하는 일 | 맞추는 값 |
| --- | --- | --- | --- |
| 1 | 차 | 축거 실측 | L (계산에 씀) |
| 2 | 받침대 | 가운데 확인 | (확인만) |
| 3 | 받침대 | 조향 부호, 모터 방향 | `speed_to_erpm_gain` 부호 |
| 4 | 바닥 | 3 m 직진 | `steering_angle_to_servo_offset` |
| 5 | 바닥 | 5 m 거리 (시연 모터를 단 뒤) | `speed_to_erpm_gain` 크기 |
| 6 | 받침대 | 좌우 끝 범위 | `servo_min`, `servo_max` |
| 7 | 바닥 | 최대 조향 원 | δ_left, δ_right (계산에 씀) |
| 8 | 계산 + 바닥 | gain 계산과 검증 | `steering_angle_to_servo_gain` |
| 9 | 파일 | odom 축거 | `vesc_to_odom_node` `wheelbase` |
| 10 | 바닥 | 원 한 바퀴 = odom 360° | (최종 확인) |
| 11 | 저장소 | `vesc.yaml`·기록표 커밋, 받는 쪽 코드 반영 | |

#### 1단계. 축거 실측

- 앞바퀴 중심과 뒷바퀴 중심 사이를 줄자로 왼쪽·오른쪽 따로 재서 평균한다. 이 값이 **L** [m]이다 (지금 코드 기본값 0.3302).
- 끝 기준: 좌우 차이 5 mm 안.
- L이 0.3302와 5 mm 넘게 다르면 11단계에서 `vehicle.yaml`과 `reactive_node.py`의 축거도 고친다.

#### 2단계. 가운데 확인 (받침대, 속도 0)

- 터미널 2: `steering_angle: 0.0, speed: 0.0`, RB를 누른 채로 둔다.
- 터미널 3: `ros2 topic echo /commands/servo/position --once` → `vesc.yaml`의 offset과 같은 값이 나와야 한다.
- 차 앞에서 앞바퀴가 차체 옆선과 평행한지 본다.
- 끝 기준: 값이 같고 바퀴가 곧다. 눈에 띄게 틀어져 있으면 4단계에서 고친다.

#### 3단계. 조향 부호와 모터 방향 (받침대)

1. **조향 부호**: `steering_angle: 0.2, speed: 0.0` → 앞바퀴가 **왼쪽**으로 꺾여야 한다.
   오른쪽으로 꺾이면 gain 부호가 반대인 차라 이 문서의 방향 규칙이 맞지 않는다. 멈추고 팀에 알린다.
2. **모터 방향**: `steering_angle: 0.0, speed: 1.0` → 바퀴가 **앞으로** 돌아야 한다.
   - 뒤로 돌면 `vesc.yaml`의 `speed_to_erpm_gain` 부호만 바꾼다 (`4614.0` → `-4614.0`). f110을 다시 띄운다.
     명령과 odom이 같은 값을 쓰므로 둘이 같이 맞는다. VESC Tool의 Invert Motor Direction은 쓰지 않는다
     (VESC 안에 저장돼서 파일만 보는 사람이 모른다).
   - 앞으로 돌 때 터미널 3에서 `ros2 topic echo /odom --field twist.twist.linear.x`가 **+**여야 한다. −면 멈추고 팀에 알린다.
- 끝 기준: +0.2에 왼쪽, `speed` +1.0에 앞, odom 속도 +.

#### 4단계. 직진 (`steering_angle_to_servo_offset`, 바닥)

- 바닥 이음매나 테이프 선에 차 중심을 맞춰 세운다. 3 m 앞에도 같은 선을 표시한다.
- `steering_angle: 0.0, speed: 1.0`으로 RB를 눌러 3 m를 간다. 저속에서 덜컹거리면 `speed: 1.5`.
- 3 m 지점에서 선과 차 중심 사이의 옆 거리를 잰다.

| 흐르는 방향 | offset |
| --- | --- |
| 왼쪽 | **올린다** |
| 오른쪽 | **내린다** |

- 30 cm 넘게 흐르면 0.01, 그보다 작으면 0.005, 거의 맞으면 0.002씩 바꾼다.
- 바꿀 때마다 f110을 다시 띄우고 2단계처럼 서보 값을 확인한 뒤 다시 3 m를 간다.
- 한 번 바꿨는데 더 흐르면 방향을 반대로 바꾼다 (3단계 1번이 맞았다면 위 규칙이 맞다).
- 끝 기준: 3 m에서 10 cm 안으로 **2번 연속**. 한 번은 차를 세운 각도 때문에 우연히 맞을 수 있다.

#### 5단계. 거리 (`speed_to_erpm_gain` 크기, 바닥, **시연 모터를 단 뒤**)

모터가 바뀌면 ERPM과 실제 속도의 관계가 바뀐다. 기본 모터로 해 둔 값은 시연 모터로 바꾼 뒤 다시 해야 한다.

1. 출발선에 차를 세우고 odom 위치를 읽는다: `ros2 topic echo /odom --field pose.pose.position --once` → x0, y0.
2. `steering_angle: 0.0, speed: 1.0`으로 약 5 m 가서 세운다. 출발 때와 **차의 같은 점**(예: 뒷바퀴 축)으로 실제 이동 거리 **D_real**을 줄자로 잰다.
3. 다시 odom 위치를 읽는다 → x1, y1. **D_odom** = √((x1 − x0)² + (y1 − y0)²).
4. 새 값 = 지금 값 × D_odom / D_real. 부호는 3단계 그대로 둔다.
   - 예: 지금 4614, D_odom 4.0 m, D_real 5.0 m → 4614 × 4.0 / 5.0 = 3691.
5. 넣고 f110을 다시 띄운 뒤 한 번 더 잰다.

- 끝 기준: D_odom이 D_real의 3% 안 (5 m에서 15 cm).
- 이 값이 바뀌면 같은 `speed` 명령에서 실제 속도도 바뀐다 (맞추면 명령 1.0 = 실제 1.0 m/s). 제어 담당에게 알린다
  (`min_speed` 1.7 같은 속도 값의 체감이 달라진다).

#### 6단계. 좌우 끝 범위 (`servo_min`, `servo_max`, 받침대)

- **왼쪽**: `steering_angle: 1.0, speed: 0.0`. 일부러 크게 줘서 서보가 `servo_min`에서 잘리게 한다.
  `servo_min`을 0.15 → 0.14 → 0.13 …으로 0.01씩 내리며 매번 f110을 다시 띄워 본다.
- 바퀴가 기계적 끝에 닿아 서보가 **웅 소리**를 내며 버티면 너무 넓은 것이다. 바로 RB를 떼고 0.02 되돌린다.
  소리 나는 채로 두면 서보가 상한다.
- **오른쪽**: `steering_angle: -1.0`으로 `servo_max`를 0.85 → 0.86 …으로 0.01씩 올린다.
- 끝 기준: 좌우 끝에서 소리 없이 멈추고, 바퀴·링크가 차체에 닿지 않는다.

#### 7단계. 최대 조향각 (δ_left, δ_right, 바닥)

1. `steering_angle: 1.0, speed: 1.0`으로 왼쪽 끝까지 꺾은 채 원을 한 바퀴 넘게 돈다. 천천히 돈다(미끄러지면 원이 커진다).
2. 도는 동안 **두 뒷바퀴**가 지나간 자리에 테이프를 붙인다(원마다 4곳 이상).
3. 안쪽 뒷바퀴 원의 지름 **D_in**, 바깥쪽 뒷바퀴 원의 지름 **D_out**을 마주 보는 테이프 사이로 잰다.
4. 뒷바퀴 축 중심의 회전 반지름 **R = (D_in + D_out) / 4**, **δ_left = atan(L / R)** (L은 1단계).
   - 예: L 0.33, D_in 2.20, D_out 2.70 → R = 1.225 → δ_left = atan(0.33 / 1.225) = 0.263 rad.
   - 차 중심(좌우 가운데, 뒤축에서 L/2 앞)이 그린 원 하나의 지름 **D**만 재도 된다: **R = √((D/2)² − (L/2)²)**.
     2026-11-23에는 이 방법을 썼다 (예: D 2.23, L 0.324 → R = 1.103 → δ = 0.2857 rad).
5. `steering_angle: -1.0`으로 같은 방법 → **δ_right**.

- 끝 기준: 같은 쪽을 두 번 재서 R 차이가 5 cm 안.

#### 8단계. gain 계산과 검증

```text
gain_왼쪽   = (servo_min − offset) / δ_left
gain_오른쪽 = (servo_max − offset) / (−δ_right)
```

- 둘 다 음수가 나온다. 차이가 10% 안이면 평균을 `steering_angle_to_servo_gain`에 넣는다.
  더 차이 나면 7단계를 다시 잰다. 좌우 최대 조향은 7단계에서 잰 δ를 믿는다(11단계에서 그 값을 넘긴다).
  - 예: offset 0.53485, servo_min 0.12, δ_left 0.40 → (0.12 − 0.53485) / 0.40 = −1.037.
- 넣고 f110을 다시 띄운다.
- 검증: `steering_angle: 0.2, speed: 1.0`으로 원을 돌아 7단계 방법으로 R을 잰다. **L / tan(0.2)**(L 0.33이면 1.63 m)와 10% 안이어야 한다.

#### 9단계. odom 축거 (`wheelbase`)

- `vesc.yaml`의 `vesc_to_odom_node:` 아래 `wheelbase: .25`를 1단계의 L로 바꾼다(들여쓰기 유지). f110을 다시 띄운다.
- 확인: `ros2 param get /vesc_to_odom_node wheelbase`.

#### 10단계. 최종 확인: 원 한 바퀴 = odom 360°

터미널 3에서 odom의 누적 회전각을 띄운다 (Ctrl+C로 끝낸다):

```bash
python3 - <<'EOF'
import math, rclpy
from nav_msgs.msg import Odometry
rclpy.init()
node = rclpy.create_node('yaw_meter')
state = {'last': None, 'total': 0.0}
def on_odom(msg):
    q = msg.pose.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    if state['last'] is not None:
        d = yaw - state['last']
        state['total'] += math.atan2(math.sin(d), math.cos(d))
    state['last'] = yaw
    print(f"\r누적 회전 {math.degrees(state['total']):7.1f} deg", end='', flush=True)
node.create_subscription(Odometry, '/odom_corrected', on_odom, 10)   # 터미널 4의 odom 노드
try:
    rclpy.spin(node)
except KeyboardInterrupt:
    print()
EOF
```

1. 출발 위치와 방향을 바닥에 테이프로 표시한다. 위 도구를 띄운 뒤 차를 그 자리에 세운다(값이 0 근처).
2. `steering_angle: 1.0, speed: 1.0`으로 원을 돌아 **출발 표시에 같은 방향으로 돌아왔을 때** 세운다.
3. 오른쪽(`steering_angle: -1.0`)도 같은 방법으로 한다 (−360° 근처).

- 끝 기준: 좌우 모두 ±360°에서 20° 안.
- 크게 벗어나면: 9단계 `wheelbase`가 0.25로 남아 있지 않은지 → 5단계(거리) → 8단계(gain) 순서로 다시 본다.

#### 11단계. 반영

1. **`vesc.yaml` 올리기**: 이 저장소의 `vesc.yaml`과 1.9 기록표를 커밋해 올린다. f1tenth_system 설치본은 고치지 않는다
   (f110은 늘 `vesc_config:=`로 이 파일을 쓴다). f110을 그렇게 띄우고 2단계(서보 값)와 4단계(3 m 직진)를 한 번 더 한다.
2. **받는 쪽 코드 고치기**: 아래 표대로 고친다.

| 받는 곳 | 고칠 것 | 영역 |
| --- | --- | --- |
| `control/gap_follow/reactive_node.py` | `steering_to_servo_gain`, `steering_to_servo_offset`, `servo_min`, `servo_max` (`vesc.yaml`과 같은 네 값). L이 다르면 `self.wheelbase` | 제어 |
| `control/wall_follow/wall_follow_node.py` | `max_left_steering` = δ_left, `max_right_steering` = δ_right (7단계 값, 줄 끝 주석도) | 제어 |
| `bringup/f1_bringup/config/vehicle.yaml` | L이 다르면 `wheelbase_m` (날짜와 함께) | 실행 |
| `f1_control` 노드 | 없음. 조향을 자르지 않고 VESC가 자른다 | |

- 제어 코드를 고치면 `control/gap_follow/test/sim_regression.py`를 다시 돌려 결과를 PR에 적는다 ([기여 규칙](../CONTRIBUTING.md) 4장).

### 1.7 문제가 생겼을 때

| 증상 | 원인 | 할 일 |
| --- | --- | --- |
| 바퀴가 왼쪽 끝까지 꺾인다 | `steering_angle`에 서보 값(0.53…)을 넣었다 | `steering_angle`은 rad. 직진은 `0.0` |
| 명령을 넣어도 안 움직인다 | RB를 안 누름, 터미널 2 명령이 꺼짐, f110이 꺼짐 | 셋을 확인한다. 서보는 마지막 위치에 머문다 |
| RB를 눌러도 안 움직인다 (`/commands/servo/position`이 안 나온다) | 조이스틱 동글을 안 꽂았거나 패드가 꺼졌다. `/dev/input/js0`이 없으면 RB 락이 안 풀린다 (2026-11-22에 겪음) | 동글을 꽂고 패드 뒤 스위치 X, 가운데 버튼으로 켠다. `ls /dev/input/js0` → `ros2 topic echo /joy --once`에서 RB를 누르면 `buttons`의 6번째(인덱스 5)가 1. joy 노드는 1초마다 다시 열어서 f110을 다시 띄우지 않아도 된다 |
| 바퀴는 앞으로 도는데 odom 속도(`linear.x`)가 −다 | f1tenth_system `vesc_ackermann/src/vesc_to_odom.cpp`가 `-state->state.speed`로 부호를 뒤집었다 (2026-11-22에 겪음) | `speed_to_erpm_gain` 부호로는 못 고친다 (명령과 odom이 늘 반대가 된다). f1tenth_system은 부트캠프 공용 저장소라 고치지 않는다 (Jetson 로컬에도 적용하지 않는다, 2026-11-22. 18:21에 한 번 적용했다가 18:44에 되돌리고 `vesc_ackermann`을 다시 빌드했다). `-`를 뺀 패치는 Jetson `~/f1tenth_system_backup_1122/`에 있다 (적용 안 함). **2026-11-26 해결**: 코스 저장소의 `vesc_odom_node`(`localization/f1_localization`)가 부호를 맞춘 `/odom_corrected`와 TF를 낸다. f1tenth_system의 `/odom`은 쓰지 않고 그 TF는 `vesc.yaml`에서 껐다 |
| 서보 직접 명령으로 주행을 안 한다 | 서보만 움직이는 명령이다 | 주행은 `/drive`에 `speed`를 준다 |
| yaml을 고쳤는데 그대로다 | f110을 다시 안 띄움, `vesc_config:=` 옵션을 빠뜨림 (빠뜨리면 f1tenth_system 설치본의 다른 값을 쓴다) | `ros2 param get`(1.4)으로 지금 값을 본다 |
| `f110: command not found` | 노트북에서 쳤다, 또는 SSH 한 줄 실행이라 alias가 없다 | Jetson에 SSH로 들어가서 친다. 한 줄로 할 때는 `ssh -t <사용자>@<차 IP> 'bash -ic "f110 vesc_config:=\$HOME/F1tenth_course_project/bringup/f1_bringup/config/vesc.yaml"'` |
| `Out-of-sync with VESC`, `Invalid end-of-frame character`가 계속 나온다 | VESC 포트를 두 프로그램이 같이 읽는다 (안 꺼진 f110, 다른 SSH 창, VESC Tool) | `ps aux \| grep -E "vesc\|bringup_launch" \| grep -v grep` → `pkill -f vesc_driver_node; pkill -f bringup_launch` → `sudo fuser -v /dev/sensors/vesc`가 비었는지 → f110을 한 번만 띄운다. 그래도 나오면 VESC Tool을 닫고 VESC USB를 다시 꽂고 배터리를 껐다 켠다 |
| `ackermann_msgs`를 못 찾는다 | 그 터미널에서 source를 안 했다 | `source ~/f1tenth_ws/install/setup.bash` |
| 조향이 전혀 안 움직인다 | VESC 설정의 Enable Servo Output이 false (2026-11-17에 겪음) | VESC Tool에서 true로 바꾼다 |
| 서보가 끝에서 웅 소리를 낸다 | 범위가 기계적 끝을 넘었다 | RB를 떼고 `servo_min/max`를 0.02 되돌린다 |
| 저속에서 덜컹거린다 | 모터 저속 제어 (VESC 튜닝 대상) | 테스트는 `speed: 1.5`로 한다. VESC 튜닝은 시연 모터를 단 뒤에 |
| VESC Tool이 "limited mode"라고 나온다 | VESC Tool 7.00과 VESC 펌웨어 6.02 버전 차이 (2026-11-17) | 설정 읽기·쓰기는 된다: 11-26 화면의 Motor Current Max 85.92 A가 실제 주행 최대 전류(86 A)와 맞았다. 바꾸기 전에 File → Save Motor Configuration XML로 백업 |
| 조이스틱을 조금만 밀어도 출발이 확 튄다 | VESC Motor Current Max가 크다 (11-29 녹화에서 출발 때 86.4 A) | VESC Tool Current 탭에서 낮춘다 (1.11, 11-29 60 A) |

### 1.8 bag 녹화 (선택)

나중에 차 없이 다시 보려면 주행하는 동안 터미널 하나를 더 열고 녹화한다. 시도마다 offset 값과 몇 번째인지 메모한다.

```bash
source ~/f1tenth_ws/install/setup.bash && mkdir -p ~/bags
ros2 bag record -o ~/bags/steer_cal_$(date +%m%d_%H%M) \
    /drive /commands/servo/position /commands/motor/speed \
    /odom /tf /tf_static /scan \
    /sensors/core /sensors/servo_position_command /sensors/imu/raw
```

### 1.9 기록표

값을 바꿀 때마다 날짜와 함께 고쳐 `vesc.yaml`과 같이 커밋한다. 지금 값은 `bringup/f1_bringup/config/vesc.yaml`에 있고,
이 표는 그 값을 언제·어떻게 정했는지 남긴다.

| 값 | 출고값 | 지금 값 | 언제·누가·어떻게 |
| --- | --- | --- | --- |
| 축거 L [m] | 0.3302 (시뮬 값) | 0.324 | 2026-11-22: 줄자 실측 왼쪽 323.5 mm, 오른쪽 325.0 mm 평균 324.25 mm (좌우 차 1.5 mm) |
| `speed_to_erpm_gain` | 4614.0 | −5583.0 | 2026-11-17: `+speed`에서 뒤로 감. 2026-11-22: 3단계 받침대에서 `+speed`에 바퀴 앞으로 돎 (부호 유지). odom 속도는 −로 나온다. 원인은 f1tenth_system `vesc_to_odom.cpp`의 `-state->state.speed` (1.7). f1tenth_system은 고치지 않기로 해서 그대로다. 해결 전. 2026-11-22 5단계 (시연 모터, gain 4614, `speed: 1.5`): 줄자 5.11 m, odom 6.866 m → 4614 × 6.866 / 5.11 = 6200.0 (18:22). 검증 주행 전. 4614일 때 실제 속도는 명령의 약 0.74배였고 (1.5 → 약 1.12 m/s), 6200이면 명령 = 실제라 같은 `speed`에서 약 34% 빨라진다. 2026-11-23 6200으로 직진 (`speed: 1.1`, RB 4.8 s + 관성): odom 5.90 m. 줄자 거리는 안 쟀다 (약 5 m라고 함). 실제가 5.0 m였다면 odom이 18% 많아 기준 밖이라 줄자로 다시 잰다. 2026-11-26: `speed: 1.0`에 바닥에서 뒤로 감 → 3단계대로 부호만 바꿔 −6200.0. 11-22에는 앞으로 갔으니 그 사이 모터 배선이나 VESC 설정(Invert Motor Direction)이 바뀌었는지 확인 필요. 같은 날 10단계 왼쪽 0.2 한 바퀴 (실제 둘레 π × 2.94 = 9.24 m)에서 odom 거리 8.32 m → 6200 × 8.32 / 9.24 = **5583** (부호 − 유지). 줄자 직진으로 확인하면 더 정확하다 |
| `steering_angle_to_servo_offset` | 0.5304 | 0.53285 | 2026-11-17 찾음, 2026-11-19 받침대에서 바퀴 곧음 확인. 2026-11-22: 2단계 서보 값 0.53485 일치, 바퀴 곧음. 4단계 3 m 직진 왼쪽 3.7 cm, 7.4 cm로 2번 연속 기준 안. 그 뒤 5단계 주행(`speed: 1.5`, 줄자 5.11 m)에서는 오른쪽 22.5 cm (3 m로 치면 약 13 cm, 기준 밖). +0.002(0.53685)도 해 봤다고 했으나 파일과 실행 중 값은 0.53485 그대로였다 (17:50 확인). 2026-11-23: 0.53485에서 3 m 직진 오른쪽 6 cm (기준 안). 더 곧게 가려고 0.002 내려 0.53285. 0.53285에서 5 m 직진 (`speed: 1.1`) 왼쪽 6 cm (기준 안, 1회) |
| `servo_min` / `servo_max` | 0.15 / 0.85 | 0.341 / 0.94 | 2026-11-22 확인: Jetson 실험 파일(`~/vesc_cal.yaml`)에 0.29 / 0.93이 들어 있었다 (언제·왜 바꿨는지 기록 없음). 2026-11-23 6단계: 범위를 0.0 / 1.0으로 풀고 받침대에서 서보 직접 명령(`/commands/servo/position`)을 0.01씩 바꿔 기계적 끝을 찾음 → 왼쪽 0.29, 오른쪽 0.96. 0.02씩 안쪽으로 0.31 / 0.94. 가운데 0.53485에서 왼쪽 0.225, 오른쪽 0.405로 좌우가 크게 다르다 (gain −1.41이면 최대 조향 왼쪽 0.159, 오른쪽 0.287 rad). 서보 혼 위치 확인 필요, 7단계 δ로 본다. 2026-11-26 8단계 B안으로 `servo_min`을 0.34로 올렸다가 (왼쪽 최대를 오른쪽에 맞춤), 왼쪽이 더 급하게 도는 건 문제가 아니라서 0.31로 되돌렸다. 왼쪽 최대 0.3315 rad, 오른쪽 0.2857 rad를 그대로 쓴다. 같은 날 다시: 좌우를 같게 하고 기계적 끝에서 여유를 두기로 해서 `servo_max` 0.94 그대로 (끝 0.96에서 0.02 안쪽, 지름 2.23 m), `servo_min` 0.341 (같은 δ 0.2857 rad, 끝 0.29에서 0.05 안쪽, 예상 지름 2.23 m). 0.95 / 0.336 (지름 2.17 m)도 생각했지만 끝에서 0.01뿐이라 안 씀. 바닥 원 검증 전 |
| δ_left / δ_right [rad] (D_in, D_out) | 0.313 / 0.263 (출고값으로 계산) | 0.3315 / 0.2857 | 2026-11-23 7단계 **오른쪽만** (`steering_angle: -1.0, speed: 1.0`, offset 0.53285, servo 0.31 / 0.94, gain −1.41): 차 중심이 그린 원 지름 2.23 m → R = √(1.115² − 0.162²) = 1.103 m → δ_right = atan(0.324 / 1.103) = 0.2857 rad (16.4°). **왼쪽은 안 했다.** 그날 표시한 지름 4 m 원은 트랙 표시였고, 녹화에 왼쪽 끝 주행이 없다. 지금 값으로 예상한 왼쪽은 0.158 rad (9.1°, 차 중심 원 지름 약 4.1 m). 2026-11-24 7단계 **왼쪽** (`steering_angle: 1.0, speed: 1.0`, 같은 설정, f110 로그에서 서보가 0.31로 잘려 감 확인): 차 중심 원 지름 1.91 m → R = √(0.955² − 0.162²) = 0.941 m → δ_left = atan(0.324 / 0.941) = 0.3315 rad (19.0°). 한 번 더 돌아 비슷하게 나왔다고 함 (2회째 값은 기록 안 함). 예상 4.1 m는 gain −1.41이 왼쪽에도 맞다는 가정이었고 측정으로 틀렸다 |
| `steering_angle_to_servo_gain` | −1.2135 | −0.80 (odom은 왼쪽 −0.72 / 오른쪽 −0.88) | 2026-11-22 확인: Jetson 실험 파일과 설치본 모두 −1.41 (언제·왜 바꿨는지 기록 없음). 2026-11-23 오른쪽만 계산: (0.94 − 0.53285) / −0.2857 = −1.425 (−1.41과 1% 차이). 왼쪽 δ를 잰 뒤 두 값의 평균을 넣는다. 그때까지 −1.41 유지. 2026-11-24 왼쪽: (0.31 − 0.53285) / 0.3315 = **−0.672**. 오른쪽 −1.425와 53% 차이 (기준 10%)라 평균을 넣지 않고 −1.41 유지. 같은 서보 이동에 왼쪽이 오른쪽보다 약 2배 꺾인다 (서보 혼·링크 비대칭 의심). 지금 설정이면 명령 왼쪽 최대 0.158 rad인데 실제 0.33 rad. 2026-11-26 오른쪽 값 −1.425를 넣었다. 왼쪽은 명령 0.156 rad에서 `servo_min` 0.31에 닿고 실제로는 0.3315 rad (왼쪽 끝 기준 실제가 명령의 약 2배). 작은 각도에서도 그런지 ±0.1 원으로 확인 전. 2026-11-26 저녁 (gain −1.425, 조향 안 되던 문제를 해결한 뒤. 해결 방법은 기록 없음, 이전 측정은 쓰지 않기로 함): 오른쪽 `-0.2` (서보 0.818) 지름 2.0 m → δ 0.3172 rad → gain −0.898, 왼쪽 `0.1` (서보 0.390) 지름 3.2 m → δ 0.2008 rad → gain −0.710. 23% 차이 (기준 10%)지만 평균 **−0.804**를 넣었다. 서보 0.818에서 2.0 m는 11-23 서보 0.94에서 2.23 m와 맞지 않아서, 조향 기계가 바뀌었을 수 있다 (확인 필요) |
| odom `wheelbase` | 0.25 | 0.324 | 2026-11-22: 1단계 L로 바꿈 |
| 원 한 바퀴 odom 회전 (왼쪽 / 오른쪽) | | −298.1° / 414.8° (f1tenth_system odom) | 2026-11-26: 왼쪽 `0.2` (gain −0.804, erpm −6200) −298.1°, 오른쪽 `-0.2` (gain −0.788, erpm −5583) 414.8°. 둘 다 기준(±360°에서 20°) 밖. `vesc_odom_node`의 좌우 gain −0.72 / −0.88은 이 두 바퀴에서 구한 값이다. 2026-11-29 사용자 판단으로 10단계 완료 처리. `/odom_corrected`로 다시 돌려 본 확인은 안 했다 |
| 모터 | 기본 모터 | 시연 모터 | 2026-11-22 5단계 때 시연 모터가 달려 있었다. 모터를 바꾸면 5단계를 다시 한다 |

### 1.10 진행 상황

마지막 갱신 2026-11-29 (10단계 완료 처리). 이어서 하는 사람은 "다음" 단계부터 한다. 값은 `bringup/f1_bringup/config/vesc.yaml`에 있다
(2026-11-22에 Jetson `~/vesc_cal.yaml`을 옮겨 왔다. 그 전 백업은 Jetson `~/vesc_cal_1122_1644.yaml`, `~/vesc_cal_1122_1822.yaml`).

| 단계 | 상태 | 결과·남은 일 |
| --- | --- | --- |
| 1 축거 | 완료 (11-22) | L = 0.324 m. `vehicle.yaml` `wheelbase_m`, `control/gap_follow/reactive_node.py` `self.wheelbase`에도 넣었다 (11단계 몫을 미리 함) |
| 2 가운데 | 완료 (11-22) | `/commands/servo/position` = 0.53485 = offset, 앞바퀴 곧음 |
| 3 부호 | 완료 (odom 부호는 11-26 `vesc_odom_node`로 해결) | +0.2에 왼쪽, `speed` +1.0에 앞 (`speed_to_erpm_gain` 부호 + 유지). 바닥에서도 앞으로 달리면 odom x가 줄었다 (yaw 약 −1°, x −29.83 → −36.69) = odom 속도 −. f1tenth_system은 고치지 않기로 해서 해결 방법을 정해야 한다 (1.7). 4단계와 5단계 거리 크기는 부호와 상관없어서 먼저 해도 된다 |
| 4 직진 | 완료 (11-26) | 11-26 저녁 gain −0.804, erpm −6200: 5 m 직진 오른쪽 8 cm (기준 안). 앞서 사용자가 한 직진은 수치 기록 없음 | 0.53485에서 3 m 왼쪽 3.7, 7.4 cm (11-22), 오른쪽 6 cm (11-23) → 0.53285로 내림. 0.53285에서 5 m 직진 왼쪽 6 cm (기준 안). 다음 직진 때 한 번 더 10 cm 안이면 완료 |
| 5 거리 | 완료 (11-26, 사용자 확인. 줄자·odom 수치 기록 없음) | 시연 모터, gain 4614, `speed: 1.5`: 줄자 5.11 m, odom 6.866 m → **6200.0** (`vesc.yaml`). 11-23 6200으로 직진(`speed: 1.1`): odom 5.90 m, 줄자 거리는 안 잼. 다음 직진 때 출발·도착 odom을 읽고 **멈춘 곳까지 줄자로** 재서 3% 안인지 본다 (odom 부호가 −라도 거리는 √((x1 − x0)² + (y1 − y0)²)라 그대로 잴 수 있다). 같은 `speed`에서 약 34% 빨라졌으니 지금까지와 같은 실제 속도는 `speed: 1.1` → 제어 담당에게 알린다 |
| 6 좌우 끝 | 완료 (11-23) | 기계적 끝 왼쪽 0.29, 오른쪽 0.96 → `servo_min` 0.31, `servo_max` 0.94. 좌우 범위가 크게 달라서(가운데에서 0.225 / 0.405) 7단계에서 δ_left, δ_right로 확인한다 **2026-12-05 재측정: 왼쪽 끝 0.14 (0.13에서 웅) → `servo_min` 0.16, 오른쪽 0.94 확인** |
| 7 최대 조향 | 완료 (오른쪽 11-23, 왼쪽 11-24) | 오른쪽: 지름 2.23 m → δ_right 0.2857 rad. 왼쪽: 지름 1.91 m (2회째도 비슷) → δ_left 0.3315 rad. 좌우 gain이 크게 달라 8단계가 막혔다 |
| 8 gain | **완료 (11-26 저녁), 명령 gain −0.80, odom은 좌우 따로** | 오른쪽 −0.898, 왼쪽 −0.710 (23% 차이)의 평균. 검증 (기준 R 1.60 m의 10% 안): 왼쪽 `0.2` 지름 2.94 m (R 1.461, −8.7%), 오른쪽 `-0.2` 지름 3.35 m (R 1.667, +4.2%) → 둘 다 기준 안. 왼쪽이 여전히 조금 더 꺾인다. 이 두 원에서 다시 계산한 gain 왼쪽 −0.737, 오른쪽 −0.838의 평균 −0.788로 바꿈 (좌우 각 약 6% 오차, 하나의 gain으로는 더 못 줄인다). 좌우 최대(±1.0) 원도 다시 재서 δ를 정한다 (11단계용). 이전 기록: `servo_min` 0.341 / `servo_max` 0.94 (좌우 최대 둘 다 0.2857 rad, 지름 약 2.23 m. 왼쪽 바닥 원 검증 전). 다음: ±0.1 원으로 가운데 근처에서도 왼쪽이 더 꺾이는지 본다. 이전 기록: | 오른쪽 −1.425, 왼쪽 −0.672 (53% 차이, 기준 10%). 평균은 어느 쪽도 안 맞아 넣지 않았다 (`vesc.yaml` −1.41 그대로). 아래 "다음에 이어서 할 순서" 1번에서 정한다 |
| 9 odom 축거 | 값 넣음 (11-22) | `vesc.yaml` `wheelbase: 0.324`. 10단계에서 확인 |
| 10 원 = odom 360° | 완료 처리 (11-29, 사용자 판단. `/odom_corrected` 한 바퀴 확인은 안 함) | 왼쪽 `0.2` 한 바퀴 (gain −0.804, erpm −6200, f1tenth_system odom): −298.1°, odom 거리 8.32 m (실제 둘레 9.24 m) → erpm 5583. 오른쪽 `-0.2` 한 바퀴 (gain −0.788, erpm −5583): 414.8° (사용자 표시기 약 400°). 두 바퀴를 같이 풀면 erpm 약 5620 (5583과 1%)이고, 남은 오차는 좌우 조향 비대칭 (왼쪽 gain 약 −0.72, 오른쪽 약 −0.88, 20% 차이). gain 하나로는 좌우 각 약 10% 틀려서 기준(±20°)을 못 맞춘다 → 좌우 gain을 따로 쓰는 `vesc_odom_node`를 만들었다 (`/odom_corrected`, 부호도 맞음). 다음: 터미널 4에 그 노드를 띄우고 표시기를 `/odom_corrected`로 바꿔 좌우 한 바퀴씩 다시. 처음 적은 −534.7°는 여러 시도가 누적된 값이라 버림 |
| 11 반영 | **코드 반영 (11-26), 시뮬 회귀·실차 확인 전** | `reactive_node.py` 서보 네 값 (−0.80, 0.53285, 0.341, 0.94 → 명령 한계 왼쪽 0.240, 오른쪽 0.509 rad), `wall_follow_node.py` 0.240 / 0.509. `vehicle.yaml`·`self.wheelbase` 0.324는 11-22에 함. `f1_control` 테스트 11개 통과. `sim_regression.py`는 Jetson에 `~/f1sim_C`가 없어 못 돌렸다 → 시뮬이 있는 PC에서 돌려 결과를 적는다. 오른쪽 실제 최대 조향(서보 0.94)은 다시 재야 한다 (11-23 0.2857 rad와 11-26 측정이 안 맞음) |

- **다음에 이어서 할 순서** (11-26 밤. offset 0.53285, 명령 gain −0.80, servo 0.341 / 0.94, erpm −5583. odom은 `vesc_odom_node`가 좌우 gain −0.72 / −0.88로 계산):
  0. **배터리 교체** (11-26 끝날 때 10.5 V). 11-26 마지막 f110은 예전 값(gain −0.788, `vesc_to_odom` TF 켜짐)으로 떠 있었다
  1. f110을 다시 띄운다 (`vesc_to_odom` TF를 끈 값이 들어가야 한다) → 터미널 4에 odom 노드 (1.4 표).
     확인: `ros2 param get /ackermann_to_vesc_node steering_angle_to_servo_gain` −0.80, `ros2 param get /vesc_to_odom_node publish_tf` false, `ros2 topic info /odom_corrected` Publisher 1
  2. 10단계: 11-29 완료 처리 (11-26 두 바퀴 기준, 1.9). `/odom_corrected`로 한 바퀴 확인은 안 했다.
     지금 odom은 `lane_follow` 지연 보정만 쓴다 (11-29 위치추정을 뺐다, `351daa9`). odom을 더 쓰게 되면 그때 좌우 한 바퀴씩 다시 본다
  3. 5단계 줄자 확인 (선택): 5 m 직진 한 번으로 `/odom_corrected` 거리가 줄자의 3% 안인지. erpm 5583은 원 둘레에서 계산한 값이다
  4. 오른쪽 끝 원 (`steering_angle: -1.0, speed: 1.0`) 지름 → 실제 δ_right. 11-23 0.2857 rad와 11-26 측정이 안 맞아서 다시 잰다. 결과를 `wall_follow_node.py` δ_right에 반영
  5. 11단계 마무리: 시뮬이 있는 PC에서 `control/gap_follow/test/sim_regression.py`를 돌려 결과를 적는다 (코드 값은 11-26에 반영함)
  - 11단계 몫 (11-26 반영함): `reactive_node.py` 서보 네 값 (−0.80, 0.53285, 0.341, 0.94),
    `wall_follow_node.py` δ. 제어 코드를 고치면
    `sim_regression.py` 결과를 적는다 (테스트 맵과 출발점은 `~/f1sim_C`에 있다. 11-23 노트북에는 없어서 못 돌렸다).
  - odom을 쓰는 곳: `race.launch.py`(car의 `lane_follow`)는 `/odom_corrected`로 연결했다. `camera:=true`로 띄울 때 odom 노드도 떠 있어야 한다.
- 11-24 f110은 22:43에 `vesc_config:=`로 한 번만 띄웠고 `Out-of-sync` 없었다. 배터리 11.0 V. 왼쪽 원 주행 중 서보 명령은 −0.877로 계산돼 0.31로 잘렸다 (로그 948회).
- 11-23 오른쪽 `steering_angle: -0.16`(반지름 2 m 예상)으로 반지름 2 m 트랙을 돌아 봤다. 트랙을 따라갔는지는 기록 없음.
  그날 주행 녹화: Jetson `~/bags/straight_1123_134559` (`/odom`, `/commands/motor/speed`, `/commands/servo/position`).
- 11-23 f110 시작 때 `Out-of-sync with VESC`가 계속 나왔다. 남아 있던 이전 f110 노드를 끄고 한 번만 띄우니 없어졌다 (1.7).
  LiDAR는 아직 안 달아서 `gl_ros_driver_udp_node`의 `Serial Number is not received`는 무시했다.
- 11-22 낮에 배터리 10.5 V였다. 바닥 주행(4단계) 전에 완충 배터리로 바꾼다. 바꾸면 f110을 다시 띄운다.
- 11-22 f110 로그에 GL LiDAR `Serial Number is not received`가 있었다. 이 장의 보정은 LiDAR를 안 써서 상관없지만, 주행 전에는 README의 GL-3 설정을 확인한다.

### 1.11 VESC 보드 설정 기록 (VESC Tool)

VESC 설정은 저장소가 아니라 **VESC 보드 안**에 있다. VESC Tool에서 바꾸면 여기에 날짜와 함께 적는다.
보기·바꾸기: f110을 끄고 → VESC USB를 노트북에 → VESC Tool Connect → **M↑**(읽기) → 바꾸고 **M↓**(쓰기) → M↑로 다시 읽어 확인 → USB를 Jetson에.

| 날짜 | 항목 (Motor Settings → General → Current) | 전 → 후 | 이유 |
| --- | --- | --- | --- |
| 2026-11-29 | Invert Motor Direction (General 탭) | True → **False** (사용자) | 팀 규칙(1장 3단계: VESC invert는 안 쓴다). 11-26에 True로 바뀌어 `speed_to_erpm_gain`을 −로 바꿨던 것을 되돌림 → `vesc.yaml` +5583, 받침대에서 +speed에 앞으로 도는 것 확인 |
| 2026-11-29 | Motor Current Max | 85.92 → **60 A** (사용자) | 카메라 데이터 녹화(`center1`) 중 출발 때 모터 전류 86.4 A, 조이스틱을 조금만 밀어도 확 튀었다. 9월 백업 XML(`f1tenth_system/vesc6_upenn_foc.xml`) 값이 60 A |

나머지 Current 탭 값은 11-26 화면 기준이고, 11-29에 같이 바꿨는지는 기록이 없다 (다음에 VESC Tool로 읽어 이 표에 적는다):
Motor Current Max Brake −85.92 A, Absolute Maximum Current 128.89 A, Slow ABS Current Limit False, Battery Current Max 99 A,
Battery Current Max Regen −60 A. 9월 백업 값은 −60, 130, True, 60, −20 A다. 11-26에 팀원이 Setup Motors FOC 마법사를 돌려
모터 값(R/L/λ, 전류 한계, 속도 PID)이 바뀌었다. R/L/λ는 마법사 측정값을 그대로 둔다.

## 2. 카메라 보정 (내부값 + extrinsic)

카메라가 찾은 테이프를 차 좌표에 놓으려면 두 가지를 잰다.

| 보정 | 무엇 | 다시 할 때 |
| --- | --- | --- |
| 내부값 (intrinsic) | 렌즈 초점거리·중심점·왜곡 (K, D) | 카메라·렌즈·해상도를 바꿀 때만 |
| extrinsic | 카메라가 차에 달린 위치 x, y, z [m]와 각도 roll, pitch, yaw. 기준은 `base_link` (뒷바퀴 축 중심 바로 아래 바닥) | **카메라가 조금이라도 움직이면** |

픽셀 → (내부값) 카메라 기준 광선 → (extrinsic) 차 기준 광선 → 바닥(z = 0)과 만나는 점이 테이프 위치다.
LiDAR 위치는 `vehicle.yaml`의 `lidar_x`로 알고 있으므로 같은 extrinsic으로 카메라와 LiDAR의 관계도 정해진다.

> **지금 코드는 아직 호모그래피다.** `lane_detection_node`를 extrinsic 투영으로 바꾸는 일과 extrinsic 계산 도구는
> 인지 담당 할 일이다 (README 8장). 바뀌기 전까지는 아래 "임시: 호모그래피"로 돌린다.

1. **장착**: 우리 차는 캠 마운트 v3(LiDAR 위, 카메라 받침 25°)를 쓴다. **2026-11-27 지금은 아래로 15°** (사용자 확인, 2.1). 설계상 렌즈는 바닥에서 약 0.24 m,
   아래로 25°다 (`vehicle.yaml` 가정값). 수업 차(높이 약 0.18 m, pitch 약 −4°로 거의 수평)보다 아래를 봐서
   화면 위쪽에 로비 배경·조명 반사가 덜 들어간다. 장착을 끝낸 뒤에는 마운트를 건드리지 않는다. 움직이면 extrinsic을
   다시 구한다. **차 앞 약 2 m까지만** 쓴다 (멀수록 1 px이 덮는 바닥이 넓어져 흐려진다).
   화면 아래쪽에 차 앞 범퍼가 찍히면 그 거리까지 `view_min_m`을 올린다.
2. **내부값**: **2026-11-27 우리 카메라로 보정 완료** (1920×1200, 50장, 전체 재투영 1.26 px. 값과 조건은 `camera_info.yaml` 머리말).
   그날 돈 명령 (드라이버에 `set_camera_info`가 없어 COMMIT 대신 SAVE → `/tmp/calibrationdata.tar.gz`의 `ost.yaml`):
   ```bash
   export DISPLAY=:1 XAUTHORITY=/run/user/1000/gdm/Xauthority   # Jetson 모니터에 창 (노트북이면 ssh -X)
   export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/wall_follow/src/f1tenth_wall_gap_follow/bringup/f1_bringup/config/fastdds_large_images.xml
   ros2 run camera_calibration cameracalibrator --size 10x7 --square 0.025 -c flir_camera --no-service-check \
       --ros-args -r image:=/flir_camera/image_raw
   ```
   보드를 화면 아래쪽에도 꼭 보여 준다 (11-27 첫 판은 아래 1/3이 비어 있었다). 아래는 처음 계획이다.
   시작값으로 수업 카메라의 `ost.yaml`을 `perception/f1_perception/config/camera_info.yaml`에 넣어 두었다
   (fx 1044.3, fy 1040.7, cx 967.3, cy 592.0, k1 −0.326). 같은 기종이라도 한 대마다 조금 다르므로 우리 카메라로 다시 잰다.
   체커보드를 화면 구석구석, 여러 기울기로 보여 준다.
   ```bash
   sudo apt install ros-humble-camera-calibration
   ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 \
       --ros-args -r image:=/flir_camera/image_raw   # --size = 안쪽 꼭짓점 수, --square = 칸 한 변 [m]
   ```
   CALIBRATE → SAVE 하면 `/tmp/calibrationdata.tar.gz` 안에 `ost.yaml`이 생긴다. `camera_info.yaml`을 이것으로 덮어쓴다.
   확인: 왜곡을 보정한 영상에서 문틀·테이프 같은 직선이 곧게 펴지는지 본다.
3. **extrinsic**:
   - 차 앞 바닥에 테이프로 점을 4개 이상 붙인다 (예: 앞 0.6~1.1 m, 좌우 ±0.25 m 사각형의 꼭짓점). 앞뒤·좌우로 넓게 퍼뜨린다.
   - 각 점을 **뒷바퀴 축 중심 바로 아래 바닥**에서 줄자로 잰다. x = 앞, y = 왼쪽(+), 오른쪽(−), z = 0 [m].
   - 카메라 프레임 하나를 저장하고 각 점의 픽셀 좌표(u = 오른쪽으로, v = 아래로)를 읽는다.
     ```bash
     ros2 run image_view image_saver --ros-args -r image:=/flir_camera/image_raw   # 없으면 sudo apt install ros-humble-image-view
     ```
   - 바닥 점, 픽셀, 내부값으로 `cv2.solvePnP`를 풀어 카메라 자세를 구하고 x, y, z, roll, pitch, yaw로 바꾼다.
     `TODO(인지)`: 이 계산을 `f1_perception`에 도구로 넣는다.
   - 결과는 차량 상수라 `bringup/f1_bringup/config/vehicle.yaml`에 적는다 ([기여 규칙](../CONTRIBUTING.md) 5장).
     줄자로 잰 카메라 높이와 계산한 z가 1~2 cm 안에서 맞는지 본다.
   - **빠른 방법 (수업 IRCV 3주차, roll = yaw = 0 가정)**: 곧은 구간에서 두 테이프가 보이는 영상 한 장으로
     ① pitch를 바꿔 가며 BEV의 두 테이프가 가장 평행해지는 각도를 찾고, ② 그 BEV에서 잰 테이프 간격과
     줄자로 잰 간격(두 테이프 **중심 사이**)의 비로 카메라 높이를 정한다. 단안 영상만으로는 높이를 알 수 없어서
     실측 길이 하나가 꼭 필요하다. 수업 차 값: 차선 0.80 m → 높이 0.178 m, pitch −4.25°.
     solvePnP 전 임시값이나 solvePnP 결과 검증용으로 쓴다. `TODO(인지)`: 이 추정도 도구로 넣는다.
     roll이나 yaw가 0이 아니면 BEV가 비뚤어지므로, 정확한 값은 위의 solvePnP로 구한다.
4. **확인**: 차 앞에 테이프 두 줄을 차선 폭만큼 떨어뜨려 직선으로 놓고 차를 가운데 둔다.
   `ros2 topic echo /perception/lane_center`의 y가 0 근처인지, 차를 옆으로 10 cm 옮기면 y가 0.1 근처로 바뀌는지 본다.

**임시: 호모그래피 (지금 코드)**. 3번에서 잰 바닥 점 네 개와 픽셀을 그대로 쓴다.
`perception/f1_perception/config/lane_detection.yaml`:

```yaml
calib_pixels: [u1, v1, u2, v2, u3, v3, u4, v4]
calib_ground: [x1, y1, x2, y2, x3, y3, x4, y4]     # 같은 꼭짓점 순서
```

호모그래피는 평평한 바닥에서만 맞고, 카메라가 움직이면 네 점을 다시 재야 한다.

### 2.1 진행 상황 (2026-11-29)

| 항목 | 상태 | 결과·남은 일 |
| --- | --- | --- |
| 카메라 드라이버 | 설정함 | 1920×1200 전체 센서, 21 fps, **자동 노출·자동 게인** (11-29 확인: 노출 약 15 ms, 게인 약 18 dB. 11-27에 '노출 고정 30 ms'라고 적은 것은 다른 기종 설정을 잘못 읽은 것). Jetson `/opt/ros/humble/share/spinnaker_camera_driver/launch/driver_node.launch.py`를 직접 고친 값이라 패키지를 업데이트하면 되돌아간다 (이전 1280×720 판 백업: Jetson `~/camera_calibration/driver_node.launch.py.1280x720.bak`). 시리얼은 `25320911` (USB iSerial `01825DCF`가 아니다). 테이프가 진행 방향과 나란해서 노출 번짐은 차선 좌우 위치에 거의 영향이 없다. 모델 학습 데이터와 주행 때 카메라 설정을 같게 둔다 |
| 내부값 | 완료 (11-27) | 위 2번 |
| 장착 | 아래로 15° (사용자) | 화면 아래 약 915 px 행부터 범퍼가 찍힌다 (바닥 0.57 m) |
| extrinsic | **완료 (11-29)** | `vehicle.yaml`: x 0.252, y −0.011, z 0.222 m, roll −1.70°, pitch 16.23°, **yaw −2.58° (오른쪽으로 2.6°)**. 상자 3곳 10점, 재투영 오차 중간값 6.8 px, 최대 8.9 px. 7점 → 10점에서 위치 1.2 cm, 각도 0.5° 안으로 바뀜 |
| 바닥 보정 (`lane_detection.yaml`) | 채움 (11-29) | `calib_pixels`/`calib_ground`를 extrinsic으로 계산 (줄자 아님), `view_min_m` 0.35 → 0.60 |

**extrinsic 하는 법 (상자 방법, `perception/f1_perception/f1_perception/lidar_camera_calib.py`)**.
위 3번의 줄자 대신, LiDAR가 바닥에 세운 상자의 세로 모서리 (x, y)를 재고 영상에서 그 모서리의 바닥 접점을 골라
solvePnP로 'LiDAR 바로 아래 바닥' 기준 카메라 자세를 구한다. LiDAR 높이 가정값이 필요 없고 카메라–LiDAR 관계를 바로 잰다.

1. 준비: 카메라와 LiDAR만 띄운다 (`ydlidar_ros2_driver_node` + f1tenth_stack `sensors.yaml`, f110은 끈다). 상자는 LiDAR 평면(약 0.17 m)보다
   높은 **골판지 상자** (11-27 낮은 상자는 스캔에 안 잡혔다. 11-29 **검은 상자는 LiDAR 빛을 먹어 한쪽 면이 빠져 모서리가 틀렸다**).
   상자 높이는 몰라도 된다 (`--box-height`를 주면 윗꼭짓점도 쓴다). **배경을 찍은 뒤 끝날 때까지 차를 움직이지 않는다.**
2. `cd ~/wall_follow/src/f1tenth_wall_gap_follow/perception/f1_perception/f1_perception` → `python3 lidar_camera_calib.py capture bg`.
   상자가 있어도 되지만, 그 상자 **바로 뒤 방향**은 이후에 새 상자가 안 잡힌다 (배경보다 가까워진 빔만 상자로 본다).
3. 상자 여러 개를 앞 0.5~2 m, 화면 왼쪽·오른쪽에 퍼뜨려 놓고 (30~45° 비스듬히) 장면마다
   `capture p1` → `corners p1 --all` (`p1_corners.png`에 모서리 번호와 대략 위치) →
   화면이 있으면 `pick p1` (클릭), 없으면 확대해서 읽은 바닥 접점을 `pick p1 --all --uv u,v u,v - ...` (번호 순서, 안 쓰는 모서리는 `-`).
   11-29는 장면 3개(상자 2개씩)로 10점. 화면 오른쪽 절반에도 점이 있어야 yaw가 안정된다.
4. `python3 lidar_camera_calib.py solve` → 재투영 오차와 `vehicle.yaml` 값. `~/calib_run/solve_check.png`에서 LiDAR 점이 상자·벽 폭에 맞는지 본다.
   11-29 원본: Jetson `~/calib_run/` (`bg`, `p1`~`p3`, `unused/`).
- 자체 시험: `python3 lidar_camera_calib.py selftest`

**남은 일**
- LiDAR 높이(`vehicle.yaml` `lidar_z_m` 0.174, 가정값)를 줄자로 잰다. 카메라 자세는 바닥 기준이라 상관없지만 LiDAR 기준 카메라 높이에 쓴다.
- `lane_detection_node`를 호모그래피에서 내부값 + extrinsic 투영으로 바꾸면 화면 가장자리 왜곡 오차(호모그래피 최대 6~24 cm)가 없어진다 (인지, README 8장).
- 확인 (위 4번): 차선 가운데서 `lane_center` y가 0 근처, 차를 옆으로 10 cm 옮기면 0.1 근처.

## 3. 노란색 범위 (HSV)

HSV는 색을 색상(H), 진하기(S), 밝기(V)로 나눈 표현이다. 밝기가 바뀌어도 H가 거의 그대로라 노란색만 고르기 쉽다.

```bash
ros2 run f1_perception check_mask 사진1.jpg 사진2.jpg --config perception/f1_perception/config/lane_detection.yaml
```

`사진_mask.png` 오른쪽에서 테이프만 자홍색으로 칠해질 때까지 `hsv_low`, `hsv_high`를 고친다.

- 시작값은 수업 실습실 테이프 값 (18, 50, 120)~(36, 255, 255)이다. 시연장 조명에서 차 카메라 프레임으로 다시 본다.
- 주황 박스(H 10~18)가 칠해지면 H 하한(첫 숫자)을 올린다. 바닥 반사가 칠해지면 S 하한(두 번째)을 올린다.
- 카메라 노출은 자동보다 고정이 낫다 (광택 바닥 반사로 밝기가 출렁인다).

## 4. 시연장에서 잴 것

| 값 | 넣을 곳 | 지금 (가정값) |
| --- | --- | --- |
| 노란 테이프 사이 간격 (두 테이프 중심 사이) | `lane_detection.yaml` `lane_width_m` | 0.80 (수업 트랙 실측) |
| 파이프 통로 폭의 절반 + 0.5 (차가 치우쳐도 양옆 벽을 보게) | `drive_selector.yaml` `wall_far_m` | 1.30 (통로 1.6 m 가정) |
| 차폭 | `vehicle.yaml` `car_width_m` | 0.31 |
| 뒤축 → LiDAR | `vehicle.yaml` `lidar_x_m`, f1tenth_stack bringup의 base_link→laser TF | 0.275 (TF 0.27) |
