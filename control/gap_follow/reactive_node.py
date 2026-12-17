#!/usr/bin/env python3
"""
Follow the Gap - 반응형 주행 노드.

파이프라인 (lidar_callback이 /scan 한 번마다 그대로 따라간다):

    1. crop      전방 FOV만 잘라낸다
    2. sanitize  NaN/inf 정리 (preprocess_lidar)
    3. disparity 장애물 모서리를 차폭만큼 넓힌다 (extend_disparities)
    4. smooth    이동평균으로 노이즈 제거 (smooth_ranges)
    5. bubble    최근접 장애물에 안전 반경 (apply_safety_bubble)
    6. gap       안전 문턱을 넘은 빔 중 최대 Gap (find_max_gap)
    7. target    Gap 안에서 목표점 (find_best_point)
    8. steer     뒤축 기준 Pure Pursuit로 조향각 (pure_pursuit)
    9. guard     차체가 휩쓸 호를 전체 스캔으로 검사해 막힌 조향을 피한다
                 (scan_points, arc_clearance, safe_steering)
   10. speed     고른 호의 남은 거리로 제동 한계 + 코너링 한계 (determine_speed)


[ threshold와 Follow the Gap을 같이 못 쓴다는 말에 대하여 ]

둘은 "어디로 갈까"를 정하는 서로 다른 두 알고리즘이다.

  threshold 방식 : free = (거리 > 문턱).  가장 '넓은' 구간의 중앙으로 간다.
  gap follow 방식: free = (버블 밖).      가장 '깊은' 빔으로 간다.

그냥 겹쳐 쓰면 깨지는 이유는 문턱이 깊이 정보를 지워버리기 때문이다.
문턱을 0.9 m로 걸면 1.0 m인 빔과 15 m인 빔이 똑같이 free(=1)가 된다.
그 상태로 "가장 긴 Gap"을 고르면 알고리즘은 조용히 의미가 바뀐다.

    "가장 깊은 쪽으로 간다"  ->  "가장 빔 개수가 많은 쪽으로 간다"

넓은 쪽이 깊은 쪽이라는 보장은 없다. 코너 진입에서 바깥 벽 쪽이
각도상 더 넓게 열려 보이면 차는 벽을 향해 조향한다. 벽까지 1.2 m면
문턱 0.9 m를 통과하므로 "주행 가능"으로 판정된다. 5 m/s에서
1.2 m는 0.24초다.

해결: 역할을 하나씩만 준다.

  threshold  = 거부권 전용. "여기는 절대 안 됨"만 판단하고 방향은 안 정한다.
               고정값이 아니라 speed * reaction_time으로 속도에 비례시킨다.
  gap follow = 방향 결정 전용. 깊이 정보를 그대로 들고 판단한다.

구체적으로 이 코드가 하는 일은 셋이다.

  1. 문턱은 빔을 0으로 만들기만 한다. 살아남은 빔의 거리값은 안 건드린다.
  2. Gap 점수는 1순위 깊이, 2순위 폭이다 (find_max_gap). 빔 개수만 세면
     막다른 넓은 공간이 옆으로 빠지는 좁은 길을 이긴다.
  3. 깊이를 자르는 상한을 두 개로 나눈다 (lidar_callback의 select_view /
     target_view). Gap을 고를 때는 고정 상한을, 목표점을 찍을 때만
     속도 연동 lookahead를 쓴다. 하나로 합치면 저속에서 상한이 낮아져
     또다시 깊이 정보가 사라진다.


[ Disparity Extender와 Gap Follow를 같이 안 쓴다는 말에 대하여 ]

둘 다 "차가 못 들어가는 틈을 목표로 삼지 않게 한다"는 같은 문제의 답이라
교과서식으로는 하나만 고른다. FTG는 최근접 한 점에 버블을, DE는 모든
모서리를 차폭만큼 확장한다. 반경을 따로 잡아 둘 다 걸면 장애물이 이중으로
부풀어 좁은 길이 사라진다. 그게 "같이 안 쓴다"의 뜻이다.

이 코드는 둘이 맡는 경우가 겹치지 않아서 같이 쓴다.

  확장 = 단차(모서리)가 있는 곳. 기둥, 코너 안쪽 끝.
  버블 = 단차 없이 이어진 면. 비스듬히 다가가는 벽은 확장이 안 걸린다.

반경은 둘 다 car_half_width + side_margin으로 같게 둔다. 그래야 기둥처럼
둘이 동시에 걸리는 곳에서 범위가 겹칠 뿐 두 배로 커지지 않는다.

시뮬 회귀 테스트 (test/sim_regression.py, 조향 0.36 rad, 충돌 수):

  둘 다 사용      obstacle  0/55   sim_map  4/40
  버블 끔         obstacle  0/55   sim_map 17/40  (헤어핀 벽에서 전부)
  확장 끔         obstacle 55/55   sim_map 40/40

(위 표는 시뮬 LiDAR가 앞 범퍼 끝에 달려 있던 때의 결과다. 아래 참고.)


[ 휩쓸림 검사: Gap이 맞아도 차체가 긁는 경우 ]

Gap 탐색은 LiDAR 한 점에서 본 '방향'만 고른다. 차체는 LiDAR보다 앞뒤로
길어서, 방향이 맞아도 몸통이 지나가는 자리에 모서리가 걸릴 수 있다.
장애물을 피해 옆으로 빠졌다가 좁은 통로로 되돌아 들어갈 때 통로 입구
모서리를 앞 범퍼나 옆면이 긁는 게 대표적이다. LiDAR가 범퍼보다 뒤에
있을수록 심하다.

그래서 조향 후보마다 "이 곡률로 계속 가면 차체 사각형이 처음 닿기까지
뒤축이 몇 m 가는가"를 전체 스캔(300도)의 점으로 계산한다 (arc_clearance).
코너 안쪽 모서리는 차 옆이나 약간 뒤에 있어서 전방 FOV로는 안 보인다.
원하는 조향의 호가 충분히 비어 있으면 그대로, 아니면 가장 가까운 안전한
조향을 쓴다 (safe_steering). 제동 거리는 그 호에서 남은 거리와 정면 거리 중
짧은 쪽이다.

시뮬 회귀 테스트 (2026-10-09, LiDAR 300도를 실차처럼 뒤축 0.275 m 앞에 둠,
충돌 수 obstacle/55, sim_map/40, 괄호는 평균 속도 m/s):

  조향 한계          이전 코드 (side_margin 0.30)   지금 코드
  0.313/0.263 (실차)  55/55 (3.14)  35/40 (3.16)    0/55 (3.47)  40/40 (3.21)
  0.36               55/55 (3.20)  20/40 (3.28)    0/55 (3.54)  22/40 (3.35)

  - 개선은 대부분 side_margin을 0.30에서 0.10으로 줄인 데서 나왔다.
    휩쓸림 검사만 켜고 끈 차이는 이 두 맵에서 오차 범위 안이었다.
  - sim_map은 0.313/0.263으로는 못 도는 코너가 있다. 0.36에서도 헤어핀에서
    절반 가까이 부딪힌다 (목표점이 FOV 끝으로 튀는 기존 약점).
  - max_speed 5.0은 조향 0.36에서 sim_map 충돌이 22에서 28로 늘어 4.5로 둔다.
"""

from ackermann_msgs.msg import AckermannDriveStamped
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


class ReactiveFollowGap(Node):
    """LiDAR로 가장 넓고 깊은 주행 공간을 찾아 달리는 ROS 2 노드."""

    def __init__(self):
        super().__init__('reactive_node')

        # --- ROS 통신 (TODO 1) ---------------------------------------
        self.scan_subscriber = self.create_subscription(
            LaserScan, '/scan', self.lidar_callback, qos_profile_sensor_data
        )
        self.drive_publisher = self.create_publisher(
            AckermannDriveStamped, '/drive', 10
        )
        # RViz 시각화 (publish_markers). RViz가 구독할 때만 만들어 보낸다.
        self.marker_publisher = self.create_publisher(
            MarkerArray, '/gap_follow/markers', 1
        )
        self.marker_ray_spacing = np.deg2rad(3.0)  # 레이를 그릴 각도 간격
        self.path_preview_time = 1.0               # 경로 원호 길이 = 속도 * 이 시간 [s]
        # 마커는 이 간격보다 자주 안 그린다 [s]. 사람 눈에는 20 Hz면 충분하고,
        # 시뮬은 스캔이 4 ms마다 와서 매번 그리면 콜백이 스캔 주기를 넘긴다.
        self.marker_period = 0.05
        self.last_marker_time = None

        # --- 차량 제원 (Traxxas Slash 4x4 Premium, F1TENTH) -----------
        # 2026-11-22 실차 줄자 실측. vehicle.yaml wheelbase_m과 같다 (시뮬 sim.yaml lf + lr = 0.3302).
        self.wheelbase = 0.324           # 앞뒤 축간 거리 [m]
        self.car_half_width = 0.155      # 차폭 0.31 m (sim.yaml width)의 절반 [m]
        # 장애물 확장/버블에 차폭 절반 외에 더 남길 여유 [m]. 통과할 길의 폭이
        # 2 * (car_half_width + side_margin)보다 좁으면 Gap에서 사라진다.
        # 0.30이면 0.91 m 미만인 길은 안 보여서, obstacle 맵의 0.65 m 통로를
        # 놓치고 막다른 옆 공간으로 들어갔다. 차체 충돌은 휩쓸림 검사가 따로
        # 막으므로 여기는 작게 둔다. 시뮬에서 0.12 이상이면 그 통로가 사라진다.
        self.side_margin = 0.11         # 2026-12-05: 0.10 → 0.11 (버블·확장 1 cm 키움)
        # 뒤축(base_link)에서 LiDAR까지 전방 거리 [m]. 실차는 f1tenth_stack
        # bringup_launch.py의 base_link->laser TF(기본 0.27 m)를 실제 장착
        # 위치로 고치고 이 값도 같이 맞춘다. 시뮬은 차량 위치가 무게중심
        # 기준이라 sim.yaml의 scan_distance_to_base_link + lr이 이 값이다.
        self.lidar_x_offset = 0.275
        # 뒤축에서 앞/뒤 범퍼까지 [m]. 길이 0.58 m(sim.yaml length)를 시뮬
        # 차량과 같은 비율로 나눈 값이다. 실차는 줄자로 재서 고친다.
        self.body_front = 0.46
        self.body_rear = 0.12

        # --- 조향 한계 (VESC 서보 매핑에서 역산) ----------------------
        # 실차에서 조향 명령은 vesc_ackermann이
        #     servo = gain * steering_angle + offset
        # 으로 바꾸고, vesc_driver가 [servo_min, servo_max]로 자른다. 그 밖의
        # 명령은 말없이 잘리므로, 노드가 그보다 큰 각을 믿고 계산하면 Pure
        # Pursuit와 휩쓸림 검사가 실제로 안 나오는 조향을 전제로 돈다.
        # 아래 네 값은 bringup/f1_bringup/config/vesc.yaml과 같아야 한다. 서보
        # 보정(offset/gain)을 바꾸면 여기도 같이 바꾼다.
        # gain이 음수라 servo_min 쪽이 왼쪽이다. 2026-11-26 보정값 (docs/calibration.md 1.9)이면
        #     왼쪽  (0.53285 - 0.16) / 0.80 = 0.466 rad (26.7도)  (2026-12-05 servo_min 0.341 → 0.16)
        #     오른쪽 (0.94 - 0.53285) / 0.80 = 0.509 rad (29.2도)
        # 명령 기준 한계다. 이 차는 조향이 좌우 비대칭이라 실제 조향각은 왼쪽이 명령보다 약 10% 크고
        # 오른쪽이 약 10% 작다 (실제 최대: 왼쪽 약 0.29 rad, 오른쪽은 다시 재기 전).
        # (출고값은 gain -1.2135, offset 0.5304, 0.15 / 0.85 → 0.313 / 0.263 rad)
        self.steering_to_servo_gain = -0.80
        self.steering_to_servo_offset = 0.53285
        self.servo_min = 0.16
        self.servo_max = 0.94
        self.max_left_steer, self.max_right_steer = self.servo_steering_range()

        # --- 휩쓸림 검사 (모듈 상단 설명 참고) ------------------------
        self.body_margin = 0.05          # 차체 둘레에 더 남길 여유 [m]
        # 차체 안쪽 + 이 거리 안의 점은 자기 차체 반사로 보고 버린다 [m].
        # 300도 LiDAR는 뒤쪽 빔이 차 위 부품(Jetson, 기둥)에 맞을 수 있다.
        self.self_hit_tolerance = 0.03
        self.steer_candidates = 33       # 서보 한계 사이 등간격 조향 후보 수 (간격 약 0.03 rad)
        # 고른 조향의 호는 최소 '속도 * commit_time'만큼 비어 있어야 한다.
        # 다음 스캔에서 조향을 바꿀 수 있으니 멈출 거리까지는 필요 없다.
        # 0.30 s로 두면 좁은 코너 입구에서 필요한 조향까지 막아 obstacle 맵
        # 55회 중 3회 부딪혔고, 0.15 s에서는 0회였다.
        # 2026-12-10: 0.15 → 0.20 (사용자 요청). 2.5 m/s에서 0.375 → 0.5 m 앞까지 닿는지 본다.
        self.commit_time = 0.20          # [s]
        self.min_commit_distance = 0.30  # [m]
        # 2026-12-10: 3.5 m/s면 0.7 m까지 봐서 위 0.30 s처럼 코너 입구 조향을 막는다. 2.5 m/s 이하(0.5 m)는 그대로
        self.max_commit_distance = 0.50  # [m]

        # --- 센서 전처리 ---------------------------------------------
        # Gap 탐색은 전방 ±75도만 쓴다. LiDAR는 300도를 보지만 그 밖의 점은
        # 휩쓸림 검사(scan_points)만 쓴다. 옆이나 뒤를 목표로 고를 일은 없다.
        self.field_of_view = np.deg2rad(150.0)
        self.max_lidar_distance = 15.0          # 거리 상한 [m]
        self.smoothing_window = 9               # 이동평균 빔 개수

        # --- 장애물 확장 ---------------------------------------------
        # 모서리에서 인접 빔 거리 차가 이만큼 나면 장애물 경계로 본다.
        self.disparity_threshold = 0.5   # [m]
        # 버블 반경도 확장 폭과 같은 car_half_width + side_margin이다. 같게 둬야
        # 둘이 안 싸운다. 둘 다 쓰는 자리에서 계산해 한쪽만 바뀌는 일을 막는다.

        # --- 안전 문턱 (거부권 전용, 방향은 안 정한다) ----------------
        # threshold = 현재 속도로 reaction_time 동안 갈 거리.
        # 5 m/s -> 1.5 m, 1 m/s -> 0.45 m 로 자동으로 따라온다.
        self.reaction_time = 0.30        # [s]
        self.min_clearance = 0.45        # 문턱 하한 [m]. 0으로 두면 안 된다.
        self.max_threshold = 1.50        # 문턱 상한 [m]

        # --- 목표점 lookahead ----------------------------------------
        # 목표점은 항상 lookahead 거리에 있다고 본다. 속도에 비례시킨다.
        self.lookahead_time = 1.00       # [s]
        self.min_lookahead = 2.00        # [m] 2026-12-03: 1.5 → 2.0 (더 멀리 보기)
        self.max_lookahead = 5.00        # [m]

        # --- Gap 선택 ------------------------------------------------
        # 이동평균 창보다 좁은 Gap은 노이즈로 본다 (폭 검사가 아니라 노이즈 가드).
        self.min_gap_beams = 2 * self.smoothing_window
        # 이 거리 안쪽 깊이 차이는 동률로 보고 폭으로 가른다 [m].
        self.depth_quantum = 0.25
        # 직전에 고른 Gap은 이만큼 더 깊은 것으로 쳐 준다 [m]. 2026-12-03: 0.5 → 2.0. 장애물 앞에서 양쪽 깊이가
        # 스캔마다 1 m 넘게 출렁여 좌우로 뒤집혔다 (bag 재생: 20° 넘는 목표 뒤집힘 21/23/40 → 7/4/6번)
        self.gap_hold_bonus = 2.0
        # 2026-12-10: 다른 Gap이 switch_depth_margin [m] 넘게 더 깊고 그 목표로 꺾는 호가 switch_clear_distance [m]
        # (휩쓸림 검사 거리가 더 짧으면 그 거리)만큼 비어 있으면 가산점을 주지 않는다. 생수병 코너에서 붙잡은 바깥 Gap은
        # 1.60 m 막다른 벽, 안쪽은 3.07 m에 호가 끝까지 비었는데 가산점 때문에 병 1.2 m 앞에서야 바꿔 박았다.
        # 장애물 옆을 지나는 중 반대편이 깊어 보이는 경우(위 12-03)는 가로질러야 해서 호가 막혀 그대로 붙잡는다
        self.switch_depth_margin = 0.5
        self.switch_clear_distance = 1.0
        # 직전 목표가 이 빔 수 안에서 구간 경계 밖으로 밀려나도 그 구간을 같은 길로 본다 (이 LiDAR 약 10°).
        # 구간이 줄어 경계 밖이 되자 같은 길로 안 봐서 반대쪽으로 뒤집혔다 (2026-12-03 23:36:25.85 bag)
        self.gap_hold_beams = 40
        # 이보다 짧게 끊긴 0(측정 실패)은 이웃 값으로 메운다.
        self.max_dropout_beams = self.smoothing_window // 2

        # --- 속도 (물리 기반) ----------------------------------------
        self.max_speed = self.declare_parameter('max_speed', 4.5).value  # 직선 최고 속도 [m/s]. race.launch.py gap_speed로 덮어쓴다
        # 어떤 경우에도 멈추지 않는다. 실차는 이보다 느리면 모터가 덜컹거린다.
        self.min_speed = self.declare_parameter('min_speed', 1.7).value  # [m/s]
        # 제동거리 계산의 전제. 차가 실제로 낼 수 있는 감속도보다
        # 반드시 작게 잡아야 한다. 여기가 안전 마진의 핵심이다.
        # 2026-12-06: 5.0 → 3.5. 5.0이면 2.4 m/s로 장애물 1 m 앞까지 안 줄여 파이프 구간에서 2.1~2.5 m/s로 박았다 (6번).
        # 실측 감속은 중간값 2.6 m/s² (bag 34번)이지만 통로가 좁아 2.5면 1.65 m부터 줄여 너무 느려서, 2.5 m/s에서
        # 1.3 m부터 줄이도록 3.5 (사용자 결정). 실측보다 커서 제동 여유는 brake_margin보다 작다
        # 2026-12-10: 파라미터로 뺐다. car-lap3(3.5 m/s)만 race.launch.py gap_max_decel로 3.0을 준다 (기본 3.5 그대로)
        self.max_decel = self.declare_parameter('max_decel', 3.5).value  # [m/s^2]
        self.max_accel = 6.0             # 가속 제한 [m/s^2]
        self.max_lat_accel = 7.0         # 코너링 횡가속도 한계 [m/s^2]
        # 이만큼 [rad] 꺾으면 min_speed까지 줄인다. 2026-12-10: 서보 한계에서 떼어 12-05 전 값(왼쪽 한계 0.24)으로 고정.
        # 12-05 왼쪽 한계가 0.466이 되자 기준도 같이 커져 0.24 rad에서 1.0 대신 1.73 m/s(랩2)로 커브·장애물 앞을 지났다
        self.steer_speed_limit = 0.24
        self.brake_margin = 0.40         # 벽 앞에 남길 거리 [m]
        self.front_probe_angle = np.deg2rad(8.0)  # 전방 거리 측정 반각
        # 장애물 근접 뒤 감속: 차체에서 caution_clearance [m] 안으로 무언가를 바짝 지나가면 caution_time [s] 동안
        # caution_speed [m/s] 이하로 간다. 2026-12-04 실차: 첫 장애물을 0.03~0.05 m로 지난 뒤 2.47 m/s까지 가속해
        # 1초 뒤 두 번째 장애물을 못 피했다. 평소 파이프 통로 벽은 0.13 m 이상이라 걸리지 않는다.
        self.caution_clearance = 0.08
        self.caution_time = 1.5
        self.caution_speed = 1.2

        # --- 조향 ----------------------------------------------------
        # Pure Pursuit에 넣는 목표점 거리의 상한 = 속도 * steer_lookahead_time.
        # 목표 '방향'은 Gap 탐색이 정하고, 이 거리는 '얼마나 빨리 그 방향으로
        # 돌아설지'만 정한다. 목표점 선택용 lookahead(최대 5 m)를 그대로 쓰면
        # 코너에서 회전 반경이 커서 바깥 벽으로 밀린다. 코너를 덜 물면
        # 조향에 배율을 곱하지 말고 이 값을 줄인다.
        self.steer_lookahead_time = 0.45  # [s]
        self.min_steer_lookahead = 0.5    # [m] 2026-12-10: 0.7 → 0.5 (최저 속도 코너에서 더 일찍 꺾기). 2026-12-03: 0.8 → 0.7
        self.max_steer_lookahead = 2.5    # [m]
        # 조향 저역통과 시상수 [s]. 5 m/s에서 좌우 진동을 막는 핵심 값.
        self.steer_tau = 0.05

        # --- 상태 ----------------------------------------------------
        self.previous_best_index = None  # 직전 목표점 (히스테리시스용)
        self.steering_cmd = 0.0          # 필터링된 조향 명령 [rad]
        self.speed_cmd = 0.0             # 직전 속도 명령 [m/s]
        self.prev_stamp = None           # 직전 콜백 시각 [s]
        self.caution_left = 0.0          # 장애물 근접 뒤 감속이 남은 시간 [s]

    # =================================================================
    # 전처리
    # =================================================================

    def preprocess_lidar(self, ranges):
        """
        LiDAR 이상값을 정리한다 (TODO 2).

        이후 모든 단계에서 0은 '주행 불가'를 뜻한다.
        NaN과 음수는 0으로, inf와 너무 먼 값은 max_lidar_distance로 자른다.

        이동평균은 여기서 하지 않는다. 평균이 모서리 단차를 뭉개버리면
        Disparity 확장이 확장할 지점을 못 찾으므로, 확장 뒤에 따로 건다.
        """
        proc = np.array(ranges, dtype=float)
        proc = np.nan_to_num(
            proc, nan=0.0, posinf=self.max_lidar_distance, neginf=0.0
        )
        return np.clip(proc, 0.0, self.max_lidar_distance)

    def smooth_ranges(self, ranges):
        """
        연속한 빔의 이동평균으로 측정 노이즈를 줄인다.

        단순 평균이 아니라 유효한 빔(> 0)만으로 평균을 낸다. 0을 그냥
        평균에 넣으면 (1) 주변 빔이 0을 메워 '주행 불가' 표시가 사라지고
        (2) 멀쩡한 이웃 빔 거리를 끌어내려 가짜 장애물을 만든다.
        """
        values = np.asarray(ranges, dtype=float)
        if values.size < self.smoothing_window:
            return values

        kernel = np.ones(self.smoothing_window, dtype=float)
        valid = (values > 0.0).astype(float)

        value_sum = np.convolve(values * valid, kernel, mode='same')
        valid_count = np.convolve(valid, kernel, mode='same')

        smoothed = np.zeros_like(values)
        np.divide(value_sum, valid_count, out=smoothed, where=valid_count > 0.0)

        # 측정 실패한 빔은 기본적으로 0(주행 불가)으로 남긴다.
        result = np.where(valid > 0.0, smoothed, 0.0)

        # 단, 짧게 끊긴 드롭아웃은 이웃 값으로 메운다. 실제 LiDAR는 빔을
        # 드문드문 놓치는데, 한 빔이 0이라고 Gap을 통째로 끊어 버리면
        # 어떤 Gap도 min_gap_beams를 못 넘겨 계속 fallback으로 빠진다.
        # 0이 길게 이어지면 진짜 근접 장애물일 수 있으므로 그대로 둔다.
        starts, ends = self.find_runs(valid == 0.0)
        short = (ends - starts) <= self.max_dropout_beams
        for start, end in zip(starts[short], ends[short]):
            result[start:end] = smoothed[start:end]

        return result

    def extend_disparities(self, ranges, angle_increment):
        """
        장애물 모서리에서 가까운 쪽 거리를 옆으로 펴 바른다 (Disparity Extender).

        모서리 한 빔 옆이 갑자기 멀어지는데, 그 먼 빔을 목표로 삼으면
        차체가 모서리를 스친다. 가까운 거리에서 차폭 절반이 차지하는
        각도만큼 먼 쪽을 덮어써서, 통과 못 하는 틈을 미리 지운다.

        이 단계 덕분에 살아남은 빔은 전부 '차 중심을 둬도 되는 방향'이다.
        그래서 이후에 폭 검사를 또 할 필요가 없다.
        """
        source = np.asarray(ranges, dtype=float)
        extended = source.copy()
        half_width = self.car_half_width + self.side_margin

        # 인접 빔 거리 차가 기준을 넘는 지점 = 모서리. i는 빔 i와 i+1 사이.
        diffs = np.diff(source)
        for index in np.flatnonzero(np.abs(diffs) > self.disparity_threshold):
            index = int(index)

            # 가까운 쪽 거리와, 그 값을 펴 나갈 방향을 정한다.
            if source[index] < source[index + 1]:
                near_distance = source[index]
                forward = True
            else:
                near_distance = source[index + 1]
                forward = False

            if near_distance <= 1e-3:   # 0 = 측정 실패, 각도 계산 불가
                continue

            # 그 거리에서 차폭 절반이 차지하는 각도를 빔 개수로 바꾼다.
            beams = int(np.ceil(
                np.arctan2(half_width, near_distance) / angle_increment
            ))

            if forward:
                lo, hi = index + 1, min(extended.size, index + 1 + beams)
            else:
                lo, hi = max(0, index + 1 - beams), index + 1

            # np.minimum이라 이미 더 가까운 값과 0은 보존된다.
            extended[lo:hi] = np.minimum(extended[lo:hi], near_distance)

        return extended

    def apply_safety_bubble(self, ranges, angle_increment):
        """
        가장 가까운 장애물 주변을 0으로 지운다 (TODO 7, 8).

        장애물이 가까울수록 같은 반경이 더 넓은 각도를 차지하므로
        지우는 빔 개수도 자동으로 늘어난다.

        Disparity 확장은 '단차'에서만 동작한다. 비스듬히 다가가는 벽처럼
        끊김 없이 이어진 면은 단차가 없어 확장이 안 걸리고, 그 벽에서
        차를 밀어내는 건 이 버블뿐이다 (모듈 상단 설명 참고).
        """
        free = np.asarray(ranges, dtype=float).copy()

        # 0은 주행 불가 표시다. inf로 바꿔야 argmin이 0을 '최근접'으로
        # 잘못 고르지 않는다.
        valid = np.where(free > 0.0, free, np.inf)
        closest_index = int(np.argmin(valid))
        closest_distance = float(valid[closest_index])
        if not np.isfinite(closest_distance):
            return free

        bubble_angle = np.arctan2(
            self.car_half_width + self.side_margin, max(closest_distance, 1e-3)
        )
        radius = int(np.ceil(bubble_angle / angle_increment))

        lo = max(0, closest_index - radius)
        hi = min(free.size, closest_index + radius + 1)
        free[lo:hi] = 0.0
        return free

    # =================================================================
    # Gap 탐색
    # =================================================================

    @staticmethod
    def find_runs(mask):
        """
        True가 연속으로 이어지는 구간들의 (시작, 끝) 인덱스를 돌려준다.
        끝은 Python slicing처럼 구간에 포함되지 않는다.

        양 끝에 False를 붙여 두면 첫 빔/마지막 빔에서 시작하거나 끝나는
        구간도 다른 구간과 똑같이 잡힌다.
        """
        padded = np.concatenate(([False], np.asarray(mask, dtype=bool), [False]))
        edges = np.diff(padded.astype(np.int8))
        return np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)

    def find_max_gap(self, free_space_ranges, reach=None):
        """
        가장 좋은 주행 가능 구간의 (시작, 끝) 인덱스를 찾는다 (TODO 3).

        입력은 max_lookahead로 잘린 배열이어야 한다. 막힌 빔은 0이다.

        순위는 1순위 '깊이', 2순위 '폭'이다. 빔 개수만 세면 알고리즘이
        "가장 깊은 쪽"이 아니라 "가장 넓은 쪽"으로 조용히 바뀐다
        (모듈 상단의 threshold 설명 참고). 막다른 벽 앞 넓은 공간이
        3 m 깊이인데 옆으로 빠지는 좁은 길이 5 m 깊이라면 좁은 길이 정답이다.

        깊이는 depth_quantum 단위로 반올림해서 비교한다. 이 안쪽 차이는
        측정 노이즈로 보고 동률 처리해, 폭이 넓은 쪽을 고른다.

        직전에 고른 구간에는 gap_hold_bonus만큼 깊이를 더해 준다.
        장애물 좌우 Gap이 엇비슷할 때 매 스캔 좌우가 뒤집히면 차는 어느
        쪽으로도 못 들어가고 직진하다가 코앞에서 풀락으로 몰아친다.
        단, reach(시작, 끝)가 '그 Gap 목표로 꺾은 호가 비어 있는 거리'를 주면, 더 깊은 다른 Gap으로
        실제로 갈 수 있을 때는 가산점을 주지 않는다 (switch_depth_margin, switch_clear_distance 참고).
        """
        free = np.asarray(free_space_ranges, dtype=float)
        starts, ends = self.find_runs(free > 0.0)
        # 깊이 점수를 매기기 전에 너무 짧은 연속 구간을 제외한다.
        wide = (ends - starts) >= self.min_gap_beams
        starts, ends = starts[wide], ends[wide]
        if starts.size == 0:
            return 0, 0

        widths = (ends - starts).astype(float)
        depths = np.array([free[s:e].max() for s, e in zip(starts, ends)])

        if self.previous_best_index is not None:
            # 직전 목표에서 가장 가까운 구간 (안에 있으면 거리 0)
            p = self.previous_best_index
            away = np.maximum(0, np.maximum(starts - p, p - (ends - 1)))
            nearest = int(np.argmin(away))
            if away[nearest] <= self.gap_hold_beams:
                need = min(self.switch_clear_distance, self.arc_horizon())
                deeper = np.flatnonzero(depths > depths[nearest] + self.switch_depth_margin)
                if reach is None or not any(reach(starts[i], ends[i]) >= need for i in deeper):
                    depths[nearest] += self.gap_hold_bonus

        # 깊이 등급에 (배열 크기 + 1)을 곱하면 폭은 절대 깊이를 못 이긴다.
        # 즉 깊이가 같을 때만 폭이 결정에 쓰인다.
        scores = (
            np.round(depths / self.depth_quantum) * (free.size + 1.0) + widths
        )
        best = int(np.argmax(scores))
        return int(starts[best]), int(ends[best])

    def find_best_point(self, start_i, end_i, ranges):
        """
        Gap 안에서 차량이 향할 목표점 인덱스를 고른다 (TODO 4).

        '가장 먼 한 빔'을 고르면 안 된다. lookahead로 잘라 둔 덕분에
        먼 구간은 전부 같은 값이 되는데, np.argmax()는 동률 중 항상
        첫 번째(= 가장 오른쪽 빔)를 골라 직선에서도 우편향이 생긴다.

        대신 '가장 긴 연속 동률 구간의 중앙'을 고른다. 동률 빔 전체의
        중앙을 쓰면 안 되는데, 벽 앞에 장애물이 있을 때 동률 구간이
        좌우로 쪼개지고 그 둘의 중앙이 정확히 장애물을 가리키기 때문이다.

        직전 목표가 이 구간(± gap_hold_beams)에 있었으면 가장 긴 묶음 대신 직전 목표에 가장 가까운
        묶음을 고른다. 장애물 앞에서 구간이 얕아지면 가장 깊은 빔이 구간 반대쪽 끝으로 옮겨 가
        목표가 좌우로 튀었다 (2026-12-03 23:36:25.85 bag).
        """
        if end_i <= start_i:
            return start_i

        gap = np.asarray(ranges[start_i:end_i], dtype=float)
        plateau = gap >= gap.max() - 1e-6
        starts, ends = self.find_runs(plateau)
        pick = int(np.argmax(ends - starts))
        p = self.previous_best_index
        if p is not None and start_i - self.gap_hold_beams <= p < end_i + self.gap_hold_beams:
            away = np.maximum(0, np.maximum(start_i + starts - p, p - (start_i + ends - 1)))
            pick = int(np.argmin(away))
        return start_i + int((starts[pick] + ends[pick] - 1) // 2)

    # =================================================================
    # 제어
    # =================================================================

    def servo_steering_range(self):
        """
        서보 클램프 양 끝이 만드는 조향각으로 (왼쪽, 오른쪽) 한계 [rad]를 구한다.

        steering = (servo - offset) / gain 이다. gain 부호에 따라 어느 끝이
        왼쪽인지 바뀌므로 두 끝을 다 계산해 큰 쪽을 왼쪽으로 본다. offset이
        범위를 벗어나 한쪽이 음수가 되면 그쪽 조향은 0으로 둔다.
        """
        ends = [
            (servo - self.steering_to_servo_offset) / self.steering_to_servo_gain
            for servo in (self.servo_min, self.servo_max)
        ]
        return max(0.0, max(ends)), max(0.0, -min(ends))

    def pure_pursuit(self, target_angle, target_distance):
        """
        LiDAR 기준 목표점을 Ackermann 조향각으로 바꾼다 (TODO 10).

            kappa = 2 * y / Ld^2,   delta = atan(L * kappa)

        Pure Pursuit 공식은 뒤축 중심 기준이다. LiDAR는 뒤축보다
        lidar_x_offset만큼 앞에 있으므로 목표점을 뒤축 좌표로 옮긴 뒤 쓴다.
        LiDAR 각도를 그대로 넣으면 alpha는 크게, Ld는 짧게 잡혀 조향이
        과해지고, 그걸 게인으로 맞추면 직선과 코너에서 오차가 서로 다르게 난다.

        목표 방향을 그대로 조향각으로 쓰면(= delta = alpha) 게인 1.0에
        감쇠가 없는 P 제어라서 5 m/s에서는 반드시 좌우로 발산한다.
        Pure Pursuit는 Ld가 길수록 출력이 작아지는 자체 감쇠가 있다.

        목표점 거리는 속도 연동 상한(steer lookahead)으로만 자르고 하한으로
        늘리지는 않는다. 실제로 0.6 m 앞인 목표를 0.8 m로 늘려 계산하면
        좁은 곳에서 조향이 모자란다.
        """
        target_distance = min(target_distance, float(np.clip(
            self.speed_cmd * self.steer_lookahead_time,
            self.min_steer_lookahead, self.max_steer_lookahead
        )))
        x = target_distance * np.cos(target_angle) + self.lidar_x_offset
        y = target_distance * np.sin(target_angle)
        curvature = 2.0 * y / max(x * x + y * y, 1e-6)
        delta = np.arctan(self.wheelbase * curvature)
        return float(delta)

    def smooth_steering(self, target_angle, dt):
        """
        조향 명령에 1차 저역통과 필터를 걸고 서보 한계로 자른다.

        LiDAR 노이즈로 목표점이 한 빔씩 튀는 것을 그대로 바퀴에 보내면
        고속에서 차가 떨린다. tau=0.05 s면 약 3 스캔에 걸쳐 따라간다.
        """
        alpha = dt / (self.steer_tau + dt)
        self.steering_cmd += alpha * (target_angle - self.steering_cmd)
        self.steering_cmd = float(np.clip(
            self.steering_cmd, -self.max_right_steer, self.max_left_steer
        ))
        return self.steering_cmd

    def arc_horizon(self):
        """휩쓸림 검사 거리 [m]. max_speed에서 멈출 수 있는 거리면 충분하다."""
        return self.max_speed ** 2 / (2.0 * self.max_decel) + self.brake_margin

    def scan_points(self, data):
        """
        전체 스캔을 뒤축 기준 (x, y) 점으로 바꾼다 (휩쓸림 검사용).

        전방 FOV로 자르지 않는다. 코너 안쪽 모서리처럼 차 옆이나 약간 뒤에
        있는 점이 바로 옆면이 긁는 점이라서 LiDAR가 보는 각도를 다 쓴다.

        이 점들은 최솟값으로 쓰이므로 한 빔짜리 튐(먼지, 반사) 하나가 곧
        조향 차단이나 급제동이 된다. 3빔 중앙값으로 그런 튐을 먼저 지운다.
        차체 안쪽에 찍힌 점은 자기 차체 반사이므로 버린다.
        """
        ranges = np.asarray(data.ranges, dtype=float)
        bad = ~np.isfinite(ranges) | (ranges <= max(float(data.range_min), 1e-3))
        ranges = np.where(bad, np.inf, ranges)
        if ranges.size >= 3:
            ranges[1:-1] = np.median(
                np.stack((ranges[:-2], ranges[1:-1], ranges[2:])), axis=0
            )

        angles = data.angle_min + np.arange(ranges.size) * data.angle_increment
        # 검사 거리 + 차체 대각선 너머는 어느 호로도 닿지 않는다.
        reach = self.arc_horizon() + np.hypot(
            self.body_front, self.car_half_width
        ) + self.body_margin
        near = ranges < reach
        x = ranges[near] * np.cos(angles[near]) + self.lidar_x_offset
        y = ranges[near] * np.sin(angles[near])

        tol = self.self_hit_tolerance
        own = (
            (x >= -self.body_rear - tol) & (x <= self.body_front + tol)
            & (np.abs(y) <= self.car_half_width + tol)
        )
        return x[~own], y[~own]

    def body_clearance(self, x, y):
        """차체 사각형에서 가장 가까운 점까지 거리 [m]. 점은 scan_points 결과 (차체 반사는 이미 빠졌다)."""
        if x.size == 0:
            return np.inf
        dx = np.maximum(0.0, np.maximum(x - self.body_front, -self.body_rear - x))
        dy = np.maximum(0.0, np.abs(y) - self.car_half_width)
        return float(np.hypot(dx, dy).min())

    def arc_clearance(self, x, y, curvatures):
        """
        곡률마다, 그 곡률로 계속 가면 차체가 처음 점에 닿기까지 뒤축이
        가는 호 길이 [m]를 돌려준다. arc_horizon()에서 자른다.

        뒤축 기준 회전 중심을 C = (0, R)로 두면 정지한 점은 차 좌표에서
        C를 중심으로 반지름 rho를 유지한 채 앞에서 뒤로 돈다. 그 원이
        차체 사각형을 지나면 언젠가 닿고, 처음 닿는 곳은 차체 앞쪽 경계
        (안쪽 옆면 또는 앞 범퍼)다. 점의 지금 각과 그 경계 각의 차이에
        R을 곱하면 남은 거리다. 점마다 닫힌 식이라 시간 적분이 필요 없다.

            안쪽 옆면에 닿는 각   acos((R - w) / rho)
            앞 범퍼에 닿는 각     asin(f / rho)
            처음 닿는 각          둘 중 작은 쪽
            rho < R - w          안쪽 옆면보다 안이라 안 닿는다
            바깥 앞 모서리보다 멀면 (진입각 < acos((R + w) / rho)) 안 닿는다

        지금 이미 여유(body_margin) 띠 안에 있는 점은 여유 없이 본다. 여유를
        그대로 두면 옆 벽에 바짝 붙은 순간 모든 조향이 '이미 충돌'이 되어
        고를 게 없다. 차체 자체에 닿는지는 그대로 검사하므로 벽 쪽으로
        꺾는 것은 여전히 막힌다.
        """
        kappa = np.asarray(curvatures, dtype=float)[:, None]
        horizon = self.arc_horizon()
        if x.size == 0:
            return np.full(kappa.shape[0], horizon)

        m = self.body_margin
        inside_margin = (
            (x >= -self.body_rear - m) & (x <= self.body_front + m)
            & (np.abs(y) <= self.car_half_width + m)
        )
        margin = np.where(inside_margin, 0.0, m)[None, :]
        w = self.car_half_width + margin
        f = self.body_front + margin
        x = x[None, :]

        # 오른쪽 회전은 y를 뒤집어 왼쪽 회전과 같은 식으로 계산한다.
        side = np.where(kappa >= 0.0, 1.0, -1.0)
        radius = 1.0 / np.maximum(np.abs(kappa), 1e-3)
        y_turn = side * y[None, :]

        rho = np.maximum(np.hypot(x, radius - y_turn), 1e-6)
        theta = np.arctan2(x, radius - y_turn)   # 뒤축 방향에서 앞쪽으로 잰 각
        entry = np.minimum(
            np.arccos(np.clip((radius - w) / rho, -1.0, 1.0)),
            np.arcsin(np.clip(f / rho, -1.0, 1.0)),
        )
        outer = np.arccos(np.clip((radius + w) / rho, -1.0, 1.0))
        hit = (rho >= radius - w) & (entry >= outer) & (theta > entry)
        arc = np.where(hit, radius * (theta - entry), np.inf)

        # 곡률이 거의 0이면 직선: 차폭 안에 있는 앞쪽 점까지의 거리.
        line = np.where((np.abs(y)[None, :] <= w) & (x > f), x - f, np.inf)
        straight = np.abs(kappa) < 1e-3
        free = np.where(straight, line, arc).min(axis=1)
        return np.minimum(free, horizon)

    def safe_steering(self, wanted, x, y, need):
        """
        원하는 조향의 호가 need [m]만큼 비어 있으면 그대로, 아니면 가장
        가까운 안전한 조향으로 바꾼다. (조향각, 그 호의 남은 거리)를 돌려준다.

        Gap 탐색이 고른 방향을 최대한 존중하고 차체가 긁는 만큼만 덜 꺾는다.
        코너 입구에서 안쪽 모서리가 걸리면 덜 꺾고 버티다가, 모서리를
        지나는 순간 원래 조향이 안전해져 그대로 돌아간다.

        안전한 후보가 하나도 없으면 원하는 조향을 그대로 둔다. 이때 '가장
        멀리 가는 호'를 고르게 했더니, 좁은 코너에서 통로 반대쪽 빈 공간으로
        꺾어 버려 오히려 부딪혔다. 남은 거리가 짧다는 사실은 속도 계획이
        감속으로 반영한다.
        """
        candidates = np.append(np.linspace(
            -self.max_right_steer, self.max_left_steer, self.steer_candidates
        ), wanted)
        free = self.arc_clearance(x, y, np.tan(candidates) / self.wheelbase)
        safe = free >= need
        if safe[-1] or not np.any(safe):
            return float(wanted), float(free[-1])

        offset = np.where(safe, np.abs(candidates - wanted), np.inf)
        best = int(np.argmin(offset))
        return float(candidates[best]), float(free[best])

    def determine_speed(self, path_distance, steering_angle):
        """
        속도를 물리 한계 두 개로 정한다 (TODO 5).

            제동:   v = sqrt(2 * a_decel * (남은 거리 - 여유))
            코너링: v = sqrt(a_lat * R),   R = L / tan|delta|

        둘 중 낮은 쪽을 쓴다. 기준 거리마다 if로 속도를 갈아끼우면
        경계에서 속도가 뚝뚝 끊기고, 감속 거리를 늘리는 순간 트랙
        대부분이 저속 구간에 걸린다. 제동거리 공식은 '멀수록 조금만,
        가까울수록 많이' 줄어들어서 직선 속도를 손해 보지 않는다.

        남은 거리는 호출하는 쪽이 정한다. 지금은 '지금 조향으로 갈 호에서
        차체가 처음 닿기까지의 거리(arc_clearance)'와 '정면 거리' 중 짧은
        쪽이다 (lidar_callback 11단계 참고).
        """
        # 제동 한계
        usable = max(0.0, path_distance - self.brake_margin)
        speed_by_brake = np.sqrt(2.0 * self.max_decel * usable)

        # 코너링 한계
        tangent = abs(np.tan(steering_angle))
        if tangent > 1e-3:
            radius = self.wheelbase / tangent
            speed_by_turn = np.sqrt(self.max_lat_accel * radius)
        else:
            speed_by_turn = np.inf

        # 조향 한계 (2026-11-29): 서보 한계까지 꺾을수록 max_speed에서 min_speed로 줄인다 (12-17부터 제곱 곡선).
        # 코너링 공식만으로는 이 차의 작은 조향 한계(2026-12-05 전 왼쪽 0.24 rad)에서 2.5 m/s 아래로 내려가지 않는다.
        # 기준은 steer_speed_limit, 좌우 같다 (호출하는 쪽이 조향 크기만 넘긴다).
        limit = self.steer_speed_limit
        ratio = min(1.0, abs(steering_angle) / limit) ** 2 if limit > 0.0 else 1.0  # 12-17 제곱: 작은 조향은 거의 안 줄임
        speed_by_steer = self.max_speed - (self.max_speed - self.min_speed) * ratio

        # 규정상 정지가 없다. 멈추면 LiDAR 화면이 영영 안 바뀌어
        # 스스로 빠져나오지도 못하므로 하한은 0이 아니라 min_speed다.
        return float(np.clip(
            min(speed_by_brake, speed_by_turn, speed_by_steer), self.min_speed, self.max_speed
        ))

    def limit_accel(self, target_speed, dt):
        """가속만 제한한다. 감속은 즉시 반영해야 안전하다."""
        self.speed_cmd = float(min(
            target_speed, self.speed_cmd + self.max_accel * dt
        ))
        return self.speed_cmd

    def publish_drive(self, steering_angle, speed):
        """조향각과 속도를 /drive로 발행한다."""
        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.drive.steering_angle = float(steering_angle)
        msg.drive.speed = float(speed)
        self.drive_publisher.publish(msg)

    # =================================================================
    # 보조
    # =================================================================

    def tick(self):
        """직전 콜백과의 시간 간격[s]. 필터와 가속 제한에 쓴다."""
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.025 if self.prev_stamp is None else now - self.prev_stamp
        self.prev_stamp = now
        return float(np.clip(dt, 1e-3, 0.1))

    def front_window(self, data):
        """전방 FOV에 해당하는 원본 ranges 인덱스 (시작, 끝)."""
        half_fov = self.field_of_view / 2.0
        start_angle = max(float(data.angle_min), -half_fov)
        end_angle = min(float(data.angle_max), half_fov)

        # index = (원하는 각도 - 첫 빔 각도) / 빔 간격
        lo = int(np.ceil((start_angle - data.angle_min) / data.angle_increment))
        hi = int(np.floor((end_angle - data.angle_min) / data.angle_increment)) + 1

        lo = int(np.clip(lo, 0, len(data.ranges)))
        hi = int(np.clip(hi, lo, len(data.ranges)))
        return lo, hi

    def front_clearance(self, proc, data, offset):
        """
        정면 ±front_probe_angle의 대표 거리[m]. 제동 판단에 쓴다.

        한 빔만 쓰면 노이즈에 휘둘리고, 평균을 쓰면 정면에 선 기둥 하나가
        주변 먼 값에 묻힌다. 하위 20 퍼센타일이 둘 사이 타협점이다.
        """
        center = (0.0 - data.angle_min) / data.angle_increment - offset
        half = int(np.ceil(self.front_probe_angle / data.angle_increment))

        lo = int(np.clip(round(center) - half, 0, proc.size))
        hi = int(np.clip(round(center) + half + 1, lo, proc.size))

        window = proc[lo:hi]
        window = window[window > 0.0]
        return float(np.percentile(window, 20)) if window.size else 0.0

    # =================================================================
    # 시각화
    # =================================================================

    def publish_markers(self, data, offset, proc, free, *, threshold,
                        lookahead, gap, target_angle, target_distance,
                        front_distance, path_distance, steering_angle, speed,
                        blocked):
        """
        이번 스캔에서 노드가 본 것과 고른 것을 RViz MarkerArray로 그린다.

        RViz에서 Add -> By topic -> /gap_follow/markers. 모두 LiDAR 프레임
        기준이라 Fixed Frame이 map이든 laser든 차를 따라다닌다.

          레이   초록 = Gap 후보, 주황 = 안전 문턱에 걸림, 빨강 = 버블이 지움.
                 길이는 Gap을 고를 때 보는 거리(max_lookahead에서 자름).
                 Disparity 확장된 빔은 벽보다 짧게, 모서리 거리에서 끝난다.
          원     노랑 = 목표점 lookahead, 파랑 = 조향 lookahead,
                 빨강 = 안전 문턱
          선     하늘 = 고른 Gap 양 끝, 보라 = 목표점(공은 Pure Pursuit가
                 실제로 겨누는 점), 흰색 = 제동에 쓰는 정면 거리
          경로   굵은 선 = 지금 조향으로 path_preview_time 동안 갈 원호.
                 초록 = 비어 있음, 주황 = 차체가 닿는 곳에서 끊김
          글자   속도, 조향각, Gap 없음 여부

        구독자가 없으면 아무것도 만들지 않고, 있어도 marker_period마다
        한 번만 그린다. 마커 생성은 Python에서 느린 편이라(그리는 스캔은
        콜백이 2.6 -> 5.1 ms) 제어 주기를 갉아먹지 않게 하려는 것이다.
        /drive는 이 함수보다 먼저 발행되므로 그 스캔의 조향 명령은 늦어지지
        않는다. 시뮬은 스캔이 4 ms마다 오므로 처음 켤 때는 RViz에서 이
        표시를 꺼 두고, 볼 때만 켠다.
        """
        if self.marker_publisher.get_subscription_count() == 0:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if (self.last_marker_time is not None
                and now - self.last_marker_time < self.marker_period):
            return
        self.last_marker_time = now

        def color(r, g, b, a=1.0):
            return ColorRGBA(r=r, g=g, b=b, a=a)

        def point(x, y, z=0.0):
            return Point(x=float(x), y=float(y), z=float(z))

        def polar(distance, angle):
            return point(distance * np.cos(angle), distance * np.sin(angle))

        def marker(ns, marker_type, scale, rgba, marker_id=0):
            m = Marker()
            m.header = data.header
            m.ns = ns
            m.id = marker_id
            m.type = marker_type
            m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = scale
            m.color = rgba
            m.lifetime.nanosec = 500_000_000   # 노드가 멈추면 0.5 s 뒤 사라짐
            return m

        def angle_of(index):
            return data.angle_min + (offset + index) * data.angle_increment

        origin = point(0.0, 0.0)
        markers = []

        # --- 레이 부채꼴 ---------------------------------------------
        green, orange, red = (
            color(0.2, 0.9, 0.2, 0.6), color(1.0, 0.6, 0.0, 0.6),
            color(0.9, 0.1, 0.1, 0.6),
        )
        step = max(1, int(round(self.marker_ray_spacing / data.angle_increment)))
        rays = marker('rays', Marker.LINE_LIST, 0.01, green)
        for i in range(0, proc.size, step):
            if proc[i] <= 0.0:
                continue
            if free[i] >= threshold:
                rgba = green
            elif free[i] > 0.0:
                rgba = orange
            else:
                rgba = red
            rays.points += [origin, polar(min(proc[i], self.max_lookahead), angle_of(i))]
            rays.colors += [rgba, rgba]
        markers.append(rays)

        # --- 원: lookahead, 조향 lookahead, 안전 문턱 ------------------
        steer_lookahead = float(np.clip(
            speed * self.steer_lookahead_time,
            self.min_steer_lookahead, self.max_steer_lookahead
        ))
        circle = np.linspace(0.0, 2.0 * np.pi, 73)
        for k, (radius, rgba) in enumerate((
            (lookahead, color(1.0, 0.9, 0.2, 0.8)),
            (steer_lookahead, color(0.3, 0.5, 1.0, 0.8)),
            (threshold, color(1.0, 0.2, 0.2, 0.8)),
        )):
            ring = marker('circles', Marker.LINE_STRIP, 0.02, rgba, k)
            ring.points = [polar(radius, t) for t in circle]
            markers.append(ring)

        # --- 선: Gap 양 끝, 목표점, 정면 거리 -------------------------
        gap_start, gap_end = gap
        if gap_end > gap_start:
            edges = marker('gap', Marker.LINE_LIST, 0.03, color(0.2, 0.8, 1.0))
            for i in (gap_start, gap_end - 1):
                edges.points += [
                    origin, polar(min(free[i], self.max_lookahead), angle_of(i))
                ]
            markers.append(edges)

        purple = color(0.9, 0.2, 0.9)
        target = marker('target', Marker.LINE_LIST, 0.05, purple)
        target.points = [origin, polar(target_distance, target_angle)]
        markers.append(target)

        aim = marker('target', Marker.SPHERE, 0.15, purple, 1)
        aim.pose.position = polar(min(target_distance, steer_lookahead), target_angle)
        markers.append(aim)

        front = marker('front', Marker.LINE_LIST, 0.03, color(1.0, 1.0, 1.0, 0.8))
        front.points = [origin, point(front_distance, 0.0)]
        markers.append(front)

        # --- 경로: 지금 조향으로 달릴 원호 (뒤축에서 시작) ---------------
        # 차체가 닿는 곳에서 끊는다. 앞 범퍼가 닿는 순간 뒤축은 path_distance
        # 만큼 와 있으므로 원호는 대략 path_distance + body_front까지다.
        preview = max(speed * self.path_preview_time, 0.5)
        reach = path_distance + self.body_front
        curvature = np.tan(steering_angle) / self.wheelbase
        s = np.linspace(0.0, min(preview, reach), 30)
        if abs(curvature) < 1e-6:
            xs, ys = s, np.zeros_like(s)
        else:
            xs = np.sin(curvature * s) / curvature
            ys = (1.0 - np.cos(curvature * s)) / curvature
        path_color = color(1.0, 0.5, 0.0) if reach < preview else color(0.1, 1.0, 0.4)
        path = marker('path', Marker.LINE_STRIP, 0.06, path_color)
        path.points = [point(x - self.lidar_x_offset, y) for x, y in zip(xs, ys)]
        markers.append(path)

        # --- 글자 ----------------------------------------------------
        status = marker('status', Marker.TEXT_VIEW_FACING, 0.25, color(1.0, 1.0, 1.0))
        status.pose.position.z = 0.6
        status.text = (
            f'{speed:.1f} m/s  {np.degrees(steering_angle):+.0f} deg'
            + ('  NO GAP' if blocked else '')
        )
        markers.append(status)

        self.marker_publisher.publish(MarkerArray(markers=markers))

    # =================================================================
    # 메인 루프
    # =================================================================

    def lidar_callback(self, data):
        """/scan 한 번마다 Follow the Gap 제어를 한 번 수행한다 (TODO 6, 9)."""

        if len(data.ranges) == 0 or data.angle_increment <= 0.0:
            return

        dt = self.tick()

        # --- 1~4. 전방만 잘라 정리하고 모서리 확장 후 평활화 -----------
        # 확장을 평활화보다 먼저 한다. 이동평균이 모서리 단차를 뭉개면
        # 확장할 지점 자체를 못 찾는다.
        offset, end = self.front_window(data)
        raw = self.preprocess_lidar(data.ranges[offset:end])
        if raw.size == 0:
            return

        proc = self.smooth_ranges(
            self.extend_disparities(raw, data.angle_increment)
        )

        # --- 5. 최근접 장애물에 안전 버블 -----------------------------
        free = self.apply_safety_bubble(proc, data.angle_increment)

        # --- 6. 현재 속도에 맞춘 lookahead와 안전 문턱 ----------------
        lookahead = float(np.clip(
            self.speed_cmd * self.lookahead_time,
            self.min_lookahead, self.max_lookahead
        ))
        threshold = float(np.clip(
            self.speed_cmd * self.reaction_time,
            self.min_clearance, self.max_threshold
        ))

        # 거리 상한이 다른 화면 두 벌을 만든다.
        #   select_view : Gap을 고를 때. 상한이 고정이라 깊이 순서가 산다.
        #                 여기에 속도 연동 lookahead를 쓰면 저속에서 상한이
        #                 1.5 m로 내려가 깊은 길과 막다른 길이 동률이 되고,
        #                 '느려서 얕은 길을 고르고 얕아서 더 느려지는' 악순환.
        #   target_view : 목표점을 찍을 때. lookahead 너머를 같은 값으로 눌러야
        #                 find_best_point()가 '뚫린 구역의 중앙'을 고른다.
        select_view = np.minimum(free, self.max_lookahead)
        target_view = np.minimum(free, lookahead)

        # --- 7. 문턱을 넘은 빔만 남기고 최대 Gap ----------------------
        # 휩쓸림 검사용 점. Gap 가산점을 뺄지 정할 때와 10단계 조향 검사에 같이 쓴다.
        points_x, points_y = self.scan_points(data)

        def reach(start, end):
            """이 Gap의 목표점으로 꺾으면 그 호가 비어 있는 거리 [m]."""
            index = self.find_best_point(start, end, target_view)
            angle = data.angle_min + (offset + index) * data.angle_increment
            distance = min(float(proc[index]), lookahead) if proc[index] > 0.0 else lookahead
            curvature = np.tan(self.pure_pursuit(angle, distance)) / self.wheelbase
            return float(self.arc_clearance(points_x, points_y, [curvature])[0])

        gap_start, gap_end = self.find_max_gap(
            np.where(free >= threshold, select_view, 0.0), reach
        )

        # 문턱이 과해서 후보가 사라지면 min_clearance까지만 낮춘다.
        # 0까지 풀면 벽에 닿은 상태에서도 그 벽 방향이 최장 Gap으로
        # 뽑혀 최대 조향으로 돌진한다.
        if gap_end == gap_start and threshold > self.min_clearance:
            gap_start, gap_end = self.find_max_gap(
                np.where(free >= self.min_clearance, select_view, 0.0), reach
            )

        # --- 8. 목표점 -----------------------------------------------
        blocked = gap_end <= gap_start
        if blocked:
            # 사방이 막혔다. 멈추는 대신 '지금 가장 열린 방향'으로
            # 최저 속도로 계속 굴러간다. 판단은 매 스캔 새로 하므로
            # Gap이 다시 보이면 즉시 정상 주행으로 복귀한다.
            self.get_logger().warn(
                '주행 가능한 Gap 없음: 최대 개방 방향으로 저속 주행',
                throttle_duration_sec=1.0
            )
            source = free if np.any(free > 0.0) else proc
            best_index = self.find_best_point(
                0, source.size, np.minimum(source, lookahead)
            )
            # 정상 판정이 아니므로 기억하지 않는다. 남겨 두면 복귀 직후
            # 낡은 방향에 가산점이 걸린다.
            self.previous_best_index = None
        else:
            best_index = self.find_best_point(gap_start, gap_end, target_view)
            self.previous_best_index = best_index

        # --- 9. 조향 --------------------------------------------------
        # 전방 부분 배열 인덱스를 원본 LaserScan 각도로 되돌린다.
        target_angle = (
            data.angle_min + (offset + best_index) * data.angle_increment
        )
        target_distance = (
            min(float(proc[best_index]), lookahead)
            if proc[best_index] > 0.0 else lookahead
        )
        requested_angle = self.pure_pursuit(target_angle, target_distance)
        wanted_angle = self.smooth_steering(requested_angle, dt)

        # --- 10. 휩쓸림 검사 -------------------------------------------
        # 막힌 조향을 피한 결과를 필터 상태에도 넣는다. 안 넣으면 다음
        # 스캔에서 필터가 막힌 쪽 값에서 다시 출발한다.
        need = min(self.max_commit_distance,
                   max(self.min_commit_distance, self.speed_cmd * self.commit_time))
        steering_angle, path_distance = self.safe_steering(
            wanted_angle, points_x, points_y, need
        )
        self.steering_cmd = steering_angle

        # --- 11. 속도 -------------------------------------------------
        # 제동 거리는 호에서 남은 거리와 정면 거리 중 짧은 쪽이다. 호만 보면
        # 차폭 띠 밖으로 비켜 선 장애물 앞에서 감속하지 않아, 그 장애물을
        # 돌아 나갈 S자 기동을 4 m/s 넘게 시작하고 못 빠져나왔다.
        # 코너링 한계는 잘린 조향이 아니라 '원한' 조향으로 계산한다.
        # 서보 한계에 걸리면 잘린 각은 실제 필요한 것보다 작아서 회전 반경을
        # 크게 보고, 돌지 못하는 코너에 오히려 더 빨리 들어간다.
        front_distance = self.front_clearance(proc, data, offset)
        if blocked:
            target_speed = self.min_speed
        else:
            target_speed = self.determine_speed(
                min(path_distance, front_distance),
                max(abs(steering_angle), abs(requested_angle))
            )

        # 장애물을 바짝 지나가면 한동안 느리게 (장애물이 연달아 있을 때 다음 것을 피할 시간을 번다)
        self.caution_left = max(0.0, self.caution_left - dt)
        near = self.body_clearance(points_x, points_y)
        if near < self.caution_clearance:
            if self.caution_left == 0.0:
                self.get_logger().info(
                    f'장애물 근접 {near:.2f} m: {self.caution_time:.1f} s 동안 {self.caution_speed:.1f} m/s 이하')
            self.caution_left = self.caution_time
        if self.caution_left > 0.0:
            target_speed = min(target_speed, max(self.caution_speed, self.min_speed))

        speed = self.limit_accel(target_speed, dt)
        self.publish_drive(steering_angle, speed)
        self.publish_markers(
            data, offset, proc, free,
            threshold=threshold, lookahead=lookahead,
            gap=(gap_start, gap_end), target_angle=target_angle,
            target_distance=target_distance, front_distance=front_distance,
            path_distance=path_distance, steering_angle=steering_angle,
            speed=speed, blocked=blocked,
        )


def main(args=None):
    """ROS 2를 초기화하고 ReactiveFollowGap 노드를 종료될 때까지 실행한다."""
    rclpy.init(args=args)
    print('Reactive Follow Gap Initialized')
    node = ReactiveFollowGap()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
