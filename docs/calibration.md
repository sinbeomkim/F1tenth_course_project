# 보정

> 문서 안내: [README](../README.md) · [기여 규칙](../CONTRIBUTING.md) · **보정** · [맵과 레이스라인](raceline.md)

실차에서 한 번씩 재야 하는 값이다. 잰 값은 yaml 주석에 날짜와 함께 적는다.

## 1. 조향 (VESC 서보)

**왜**: 조향 명령(rad)은 VESC 설정(`~/f1tenth_ws/src/f1tenth_system/f1tenth_stack/config/vesc.yaml`)에서

```text
servo = steering_angle_to_servo_gain × 조향각 + steering_angle_to_servo_offset
servo는 [servo_min, servo_max]로 잘린다
```

로 바뀐다. 2026-10 기준 이 파일은 F1TENTH 출고 기본값(gain −1.2135, offset 0.5304, 0.15~0.85)이라
최대 조향이 왼쪽 0.313 rad, 오른쪽 0.263 rad로 좌우가 다르고, 직진도 보장되지 않는다.
gain이 음수라 `servo_min` 쪽이 왼쪽이다.

**빌드 없이 시험하기**: 설치본을 복사해 고치고, 그 파일로 드라이버를 띄운다. 값을 바꿀 때마다 `f110`을 껐다 켠다.

```bash
cp ~/f1tenth_ws/install/f1tenth_stack/share/f1tenth_stack/config/vesc.yaml ~/vesc_cal.yaml
f110 vesc_config:=$HOME/vesc_cal.yaml                                   # 터미널 1
ros2 topic pub -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped \
    "{drive: {steering_angle: 0.0, speed: 0.0}}"                        # 터미널 2. 조이스틱 RB를 누르고 있는 동안만 적용
```

끝나면 `~/vesc_cal.yaml`을 `~/f1tenth_ws/src/f1tenth_system/f1tenth_stack/config/vesc.yaml`로 복사하고
`colcon build --packages-select f1tenth_stack`. Jetson의 `vesc.yaml`은 이 저장소에 없으므로 네 값을 아래 5번 파일들과 PR에 꼭 남긴다.

**순서** (차를 받침대에 올리거나 넓은 곳에서 저속으로)

1. **직진**: 조향 0으로 천천히 직진시키며 한쪽으로 흐르면 `steering_angle_to_servo_offset`을 0.005씩 고친다.
2. **끝 범위**: `servo_min`을 조금씩 내리고 `servo_max`를 조금씩 올려, 바퀴가 기계적 끝에 닿기 **직전**까지 넓힌다.
   서보가 끝에서 웅 소리를 내며 버티면 너무 넓은 것이다 (서보가 상한다).
3. **최대 조향각**: 왼쪽 끝까지 꺾고 저속으로 원을 돌아 바닥에 남긴 원의 지름을 잰다. 뒤축 중심 궤적의 반지름 R로
   `δ_left = atan(0.3302 / R)`. 오른쪽도 같은 방법으로 `δ_right`.
4. **gain**: `gain = (servo_min − offset) / δ_left` (음수). 오른쪽으로 `(servo_max − offset) / (−δ_right)`도 계산해 비슷한지 본다.
   많이 다르면 평균을 쓰고 좌우 한계는 3번에서 잰 값을 믿는다.
5. **반영** (한 PR로):
   - `vesc.yaml`의 네 값 (Jetson의 `~/f1tenth_ws`)
   - `control/gap_follow/reactive_node.py`의 `steering_to_servo_gain/offset`, `servo_min/max` (vesc.yaml과 같은 네 값)
   - `control/wall_follow/wall_follow_node.py`의 `max_left_steering`, `max_right_steering` (3번 값)
   - 레이스라인 계산의 `curvlim = tan(min(δ_left, δ_right)) / 0.3302` ([raceline.md](raceline.md) 3장)
   - 우리 노드(`f1_control`)는 조향을 자르지 않으므로 고칠 것이 없다. VESC가 자른다.

## 2. 카메라 보정 (내부값 + extrinsic)

카메라가 찾은 테이프를 차 좌표에, 나아가 라이다 맵에 놓으려면 두 가지를 잰다.

| 보정 | 무엇 | 다시 할 때 |
| --- | --- | --- |
| 내부값 (intrinsic) | 렌즈 초점거리·중심점·왜곡 (K, D) | 카메라·렌즈·해상도를 바꿀 때만 |
| extrinsic | 카메라가 차에 달린 위치 x, y, z [m]와 각도 roll, pitch, yaw. 기준은 `base_link` (뒷바퀴 축 중심 바로 아래 바닥) | **카메라가 조금이라도 움직이면** |

픽셀 → (내부값) 카메라 기준 광선 → (extrinsic) 차 기준 광선 → 바닥(z = 0)과 만나는 점이 테이프 위치다.
LiDAR 위치는 `vehicle.yaml`의 `lidar_x`로 알고 있으므로 같은 extrinsic으로 카메라와 LiDAR의 관계도 정해진다.
이렇게 차 좌표로 놓은 테이프를 위치추정으로 라이다 맵에 옮긴다 ([raceline.md](raceline.md) 2장).

> **지금 코드는 아직 호모그래피다.** `lane_detection_node`를 extrinsic 투영으로 바꾸는 일과 extrinsic 계산 도구는
> 인지 담당 할 일이다 (README 8장). 바뀌기 전까지는 아래 "임시: 호모그래피"로 돌린다.

1. **장착**: 수업 차는 FLIR Blackfly S가 마운트에 고정돼 있다 (IRCV 3주차 기준 렌즈 높이 약 0.18 m, pitch 약 −4°로 거의 수평).
   마운트를 바꾸지 않는다. 바꾸면 extrinsic을 다시 구해야 한다. 이 높이에서는 **차 앞 약 2 m까지만** 쓸 만하다
   (멀수록 1 px이 덮는 바닥이 넓어져 흐려진다. 수업 슬라이드: 0.5 m에서 1.3 mm/px, 2.5 m에서 3.3 cm/px).
2. **내부값**: 시작값으로 수업 카메라의 `ost.yaml`을 `perception/f1_perception/config/camera_info.yaml`에 넣어 두었다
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
| 파이프 통로 폭의 절반보다 조금 큰 값 | `drive_selector.yaml` `wall_far_m` | 1.00 |
| 차선 폭에 맞춘 개입 기준 | `drive_selector.yaml` `guard_enter_m`, `guard_exit_m` | 0.15, 0.05 |
| 차폭 | `vehicle.yaml` `car_width_m` | 0.31 |
| 뒤축 → LiDAR | `vehicle.yaml` `lidar_x_m`, f1tenth_stack bringup의 base_link→laser TF | 0.275 (TF 0.27) |
