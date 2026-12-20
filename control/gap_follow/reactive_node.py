#!/usr/bin/env python3
"""
Follow the Gap 반응형 주행 노드 (라이다 구간).

/scan 한 번마다 처리 순서 (lidar_callback):

    1. crop      전방 150°만 사용 (front_window)
    2. sanitize  NaN/inf 정리 (preprocess_lidar)
    3. disparity 장애물 모서리를 차폭만큼 확장 (extend_disparities)
    4. smooth    9빔 이동평균 (smooth_ranges)
    5. bubble    최근접 장애물에 안전 반경 (apply_safety_bubble)
    6. gap       안전 문턱을 넘은 빔 중 가장 깊은 Gap (find_max_gap)
    7. target    Gap 안 목표점 (find_best_point)
    8. steer     뒤축 기준 Pure Pursuit + 저역통과 (pure_pursuit, smooth_steering)
    9. guard     조향 후보마다 차체가 지나갈 호를 전체 스캔으로 검사 (arc_clearance, safe_steering)
   10. speed     제동·코너링·조향 한계 중 최솟값 (determine_speed)

설계 메모
- 안전 문턱은 가까운 빔을 0으로 지우는 역할만 하고, 방향은 Gap 깊이로 결정.
  문턱 통과 여부(0/1)로만 Gap을 고르면 '가장 깊은 쪽'이 '빔이 가장 많은 쪽'으로 바뀌어 코너 바깥 벽으로 향함.
- Gap 순위는 깊이 우선, 폭은 깊이가 같을 때만 비교. Gap 선택은 고정 상한(max_lookahead),
  목표점은 속도 연동 lookahead로 잘라 저속에서도 깊이 정보 유지.
- 확장(모서리)과 버블(끊김 없는 면)은 맡는 경우가 달라 함께 사용. 반경은 둘 다
  car_half_width + side_margin으로 같게 둬서 겹쳐도 두 배가 되지 않음.
  확장을 끄면 시뮬 회귀(tools/sim_regression.py) obstacle 맵 55회 모두 충돌.
- Gap 탐색은 LiDAR 한 점에서 본 방향만 고르므로, 앞뒤로 긴 차체가 모서리를 긁는지는
  휩쓸림 검사가 따로 확인. 코너 안쪽 모서리는 차 옆·뒤에 있어 전방 FOV 밖이라 300° 전체 스캔 사용.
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

        # --- ROS 통신 ------------------------------------------------
        self.scan_subscriber = self.create_subscription(
            LaserScan, '/scan', self.lidar_callback, qos_profile_sensor_data
        )
        self.drive_publisher = self.create_publisher(
            AckermannDriveStamped, '/drive', 10
        )
        # RViz 시각화 (publish_markers). 구독자가 있을 때만 생성
        self.marker_publisher = self.create_publisher(
            MarkerArray, '/gap_follow/markers', 1
        )
        self.marker_ray_spacing = np.deg2rad(3.0)  # 레이를 그릴 각도 간격
        self.path_preview_time = 1.0               # 경로 원호 길이 = 속도 * 이 시간 [s]
        self.marker_period = 0.05                  # 마커 최소 간격 [s]. 시뮬 스캔(4 ms)마다 그리면 콜백이 밀림
        self.last_marker_time = None

        # --- 차량 제원 (vehicle.yaml과 같은 값) ------------------------
        self.wheelbase = 0.324           # 축거 [m], 실차 실측
        self.car_half_width = 0.155      # 차폭 0.31 m의 절반 [m]
        # 확장·버블에 차폭 절반 외에 더 둘 여유 [m]. 폭이 2 * (car_half_width + side_margin)보다 좁은 길은
        # Gap에서 사라지므로 작게 유지. 차체 충돌은 휩쓸림 검사가 따로 확인
        self.side_margin = 0.11
        self.lidar_x_offset = 0.275      # 뒤축(base_link) → LiDAR 전방 거리 [m]. TF base_link→laser와 같은 값
        self.body_front = 0.46           # 뒤축 → 앞 범퍼 [m]
        self.body_rear = 0.12            # 뒤축 → 뒤 범퍼 [m]

        # --- 조향 한계 (VESC 서보 매핑에서 역산) ----------------------
        # 조향 명령은 servo = gain * steering_angle + offset으로 바뀌고 [servo_min, servo_max]에서 잘림.
        # 실제로 나오는 조향만 계산에 쓰도록 같은 매핑을 역산. 네 값은 bringup/f1_bringup/config/vesc.yaml과 같아야 함.
        # gain이 음수라 servo_min 쪽이 왼쪽: 왼쪽 0.466 rad, 오른쪽 0.509 rad (명령 기준)
        self.steering_to_servo_gain = -0.80
        self.steering_to_servo_offset = 0.53285
        self.servo_min = 0.16
        self.servo_max = 0.94
        self.max_left_steer, self.max_right_steer = self.servo_steering_range()

        # --- 휩쓸림 검사 ---------------------------------------------
        self.body_margin = 0.05          # 차체 둘레 여유 [m]
        self.self_hit_tolerance = 0.03   # 차체 안쪽 + 이 거리 안의 점은 자기 차체(Jetson, 기둥) 반사로 보고 제외 [m]
        self.steer_candidates = 33       # 서보 한계 사이 등간격 조향 후보 수 (간격 약 0.03 rad)
        # 고른 조향의 호가 비어 있어야 하는 거리 = 속도 * commit_time (min~max로 제한).
        # 다음 스캔에서 조향을 바꿀 수 있어 정지 거리까지는 불필요. 크게 잡으면 코너 입구에서 필요한 조향까지 막힘
        self.commit_time = 0.20          # [s]
        self.min_commit_distance = 0.30  # [m]
        self.max_commit_distance = 0.50  # [m]

        # --- 센서 전처리 ---------------------------------------------
        self.field_of_view = np.deg2rad(150.0)  # Gap 탐색 범위 (전방 ±75°). 나머지 점은 휩쓸림 검사에만 사용
        self.max_lidar_distance = 15.0          # 거리 상한 [m]
        self.smoothing_window = 9               # 이동평균 빔 개수

        # --- 장애물 확장 ---------------------------------------------
        self.disparity_threshold = 0.5   # 인접 빔 거리 차가 이보다 크면 장애물 모서리 [m]

        # --- 안전 문턱: 속도 * reaction_time (가까운 빔을 지우기만 하고 방향은 안 정함) ---
        self.reaction_time = 0.30        # [s]
        self.min_clearance = 0.45        # 문턱 하한 [m]. 0이면 벽에 닿은 상태에서도 벽 방향을 Gap으로 고름
        self.max_threshold = 1.50        # 문턱 상한 [m]

        # --- 목표점 lookahead: 속도 * lookahead_time ------------------
        self.lookahead_time = 1.00       # [s]
        self.min_lookahead = 2.00        # [m]
        self.max_lookahead = 5.00        # [m]

        # --- Gap 선택 ------------------------------------------------
        self.min_gap_beams = 2 * self.smoothing_window  # 이보다 좁은 Gap은 노이즈로 제외
        self.depth_quantum = 0.25        # 이 안쪽 깊이 차이는 동률로 보고 폭으로 비교 [m]
        # 직전 Gap에 더해 주는 깊이 [m]. 장애물 앞에서 좌우 Gap 깊이가 출렁여 목표가 뒤집히는 것 방지
        self.gap_hold_bonus = 2.0
        # 다른 Gap이 이만큼 더 깊고 그 목표로 꺾는 호가 switch_clear_distance만큼 비어 있으면 가산점 없음.
        # 막다른 Gap을 붙잡고 장애물 앞까지 가는 것 방지
        self.switch_depth_margin = 0.5   # [m]
        self.switch_clear_distance = 1.0  # [m]
        self.gap_hold_beams = 40         # 직전 목표가 Gap 경계에서 이 빔 수(약 10°) 안이면 같은 Gap으로 봄
        self.max_dropout_beams = self.smoothing_window // 2  # 이보다 짧게 끊긴 0(측정 실패)은 이웃 값으로 메움

        # --- 속도 (물리 기반) ----------------------------------------
        self.max_speed = self.declare_parameter('max_speed', 4.5).value  # 최고 속도 [m/s], launch 인자 gap_max_speed
        self.min_speed = self.declare_parameter('min_speed', 1.7).value  # 최저 속도 [m/s]. 정지 없음 (실차 모터가 저속에서 덜컹거림)
        # 제동거리 계산에 쓰는 감속도 [m/s^2]. 실측 중간값 2.6보다 크게 잡아 좁은 통로에서 너무 일찍 줄이지 않음
        self.max_decel = self.declare_parameter('max_decel', 3.5).value
        self.max_accel = 6.0             # 가속 제한 [m/s^2]
        self.max_lat_accel = 7.0         # 코너링 횡가속도 한계 [m/s^2]
        self.steer_speed_limit = 0.24    # 이만큼 [rad] 꺾으면 min_speed까지 감속 (좌우 공통)
        self.brake_margin = 0.40         # 벽 앞에 남길 거리 [m]
        self.front_probe_angle = np.deg2rad(8.0)  # 정면 거리 측정 반각
        # 차체에서 caution_clearance 안으로 장애물을 지나면 caution_time 동안 caution_speed 이하.
        # 장애물이 연달아 있을 때 다음 것을 피할 시간 확보. 파이프 통로 벽(0.13 m 이상)에는 안 걸림
        self.caution_clearance = 0.08    # [m]
        self.caution_time = 1.5          # [s]
        self.caution_speed = 1.2         # [m/s]

        # --- 조향 ----------------------------------------------------
        # Pure Pursuit 목표점 거리 상한 = 속도 * steer_lookahead_time. 방향은 Gap이 정하고, 이 값은 얼마나 빨리
        # 돌아설지만 결정. 목표점 lookahead(최대 5 m)를 그대로 쓰면 코너에서 바깥 벽으로 밀림
        self.steer_lookahead_time = 0.45  # [s]
        self.min_steer_lookahead = 0.5    # [m]
        self.max_steer_lookahead = 2.5    # [m]
        self.steer_tau = 0.05             # 조향 저역통과 시상수 [s]. 고속 좌우 진동 방지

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
        LiDAR 이상값 정리. 이후 모든 단계에서 0은 '주행 불가'.
        NaN·음수 → 0, inf·먼 값 → max_lidar_distance.
        이동평균은 확장 뒤에 따로 적용 (평균이 모서리 단차를 뭉개면 확장 지점을 못 찾음).
        """
        proc = np.array(ranges, dtype=float)
        proc = np.nan_to_num(
            proc, nan=0.0, posinf=self.max_lidar_distance, neginf=0.0
        )
        return np.clip(proc, 0.0, self.max_lidar_distance)

    def smooth_ranges(self, ranges):
        """
        유효한 빔(> 0)만으로 이동평균. 0을 평균에 넣으면 '주행 불가' 표시가 사라지고
        이웃 빔 거리를 끌어내려 가짜 장애물이 생김.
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

        result = np.where(valid > 0.0, smoothed, 0.0)

        # 짧은 측정 실패는 이웃 값으로 메움 (한 빔 때문에 Gap이 끊기지 않게). 길게 이어진 0은 근접 장애물일 수 있어 유지
        starts, ends = self.find_runs(valid == 0.0)
        short = (ends - starts) <= self.max_dropout_beams
        for start, end in zip(starts[short], ends[short]):
            result[start:end] = smoothed[start:end]

        return result

    def extend_disparities(self, ranges, angle_increment):
        """
        Disparity Extender: 모서리에서 가까운 쪽 거리를 차폭 절반 + 여유만큼의 각도로 먼 쪽에 덮어씀.
        모서리 바로 옆 먼 빔을 목표로 잡아 차체가 스치는 것 방지. 남은 빔은 모두 차 중심을 둬도 되는 방향.
        """
        source = np.asarray(ranges, dtype=float)
        extended = source.copy()
        half_width = self.car_half_width + self.side_margin

        # 모서리 index = 빔 index와 index+1 사이
        diffs = np.diff(source)
        for index in np.flatnonzero(np.abs(diffs) > self.disparity_threshold):
            index = int(index)

            if source[index] < source[index + 1]:
                near_distance = source[index]
                forward = True
            else:
                near_distance = source[index + 1]
                forward = False

            if near_distance <= 1e-3:   # 0 = 측정 실패, 각도 계산 불가
                continue

            # 그 거리에서 차폭 절반이 차지하는 각도 → 빔 개수
            beams = int(np.ceil(
                np.arctan2(half_width, near_distance) / angle_increment
            ))

            if forward:
                lo, hi = index + 1, min(extended.size, index + 1 + beams)
            else:
                lo, hi = max(0, index + 1 - beams), index + 1

            # 더 가까운 값과 0은 유지
            extended[lo:hi] = np.minimum(extended[lo:hi], near_distance)

        return extended

    def apply_safety_bubble(self, ranges, angle_increment):
        """
        가장 가까운 장애물 주변을 0으로 지움 (가까울수록 지우는 각도가 넓어짐).
        확장은 단차에서만 동작하므로, 비스듬히 다가가는 벽처럼 끊김 없는 면은 이 버블이 담당.
        """
        free = np.asarray(ranges, dtype=float).copy()

        # argmin이 0(주행 불가)을 최근접으로 고르지 않게 inf로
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
        """True가 이어지는 구간들의 (시작, 끝) 인덱스. 끝은 slicing처럼 미포함."""
        padded = np.concatenate(([False], np.asarray(mask, dtype=bool), [False]))
        edges = np.diff(padded.astype(np.int8))
        return np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)

    def find_max_gap(self, free_space_ranges, reach=None):
        """
        가장 좋은 Gap의 (시작, 끝) 인덱스. 입력은 max_lookahead로 자른 배열, 막힌 빔은 0.

        순위: 깊이(depth_quantum 단위 반올림) 우선, 같으면 폭.
        직전 Gap에는 gap_hold_bonus를 더해 좌우 뒤집힘 방지. 단, reach(시작, 끝)로 확인해
        더 깊은 다른 Gap으로 실제로 꺾을 수 있으면 가산점 없음.
        """
        free = np.asarray(free_space_ranges, dtype=float)
        starts, ends = self.find_runs(free > 0.0)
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

        # 깊이 등급 * (배열 크기 + 1): 폭은 깊이가 같을 때만 영향
        scores = (
            np.round(depths / self.depth_quantum) * (free.size + 1.0) + widths
        )
        best = int(np.argmax(scores))
        return int(starts[best]), int(ends[best])

    def find_best_point(self, start_i, end_i, ranges):
        """
        Gap 안 목표점 인덱스: 가장 깊은 값이 이어지는 가장 긴 구간의 중앙.
        argmax(가장 먼 한 빔)는 동률 중 첫 빔(오른쪽)을 골라 우편향, 동률 빔 전체의 중앙은
        장애물 앞에서 장애물을 가리킴. 직전 목표가 이 Gap(± gap_hold_beams)에 있으면 그에 가장 가까운 구간 선택.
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
        """서보 범위 양 끝의 조향각 (왼쪽, 오른쪽) [rad]. steering = (servo - offset) / gain."""
        ends = [
            (servo - self.steering_to_servo_offset) / self.steering_to_servo_gain
            for servo in (self.servo_min, self.servo_max)
        ]
        return max(0.0, max(ends)), max(0.0, -min(ends))

    def pure_pursuit(self, target_angle, target_distance):
        """
        LiDAR 기준 목표점 → 조향각 (Pure Pursuit, 뒤축 기준).

            kappa = 2 * y / Ld^2,   delta = atan(L * kappa)

        목표점을 뒤축 좌표로 옮긴 뒤 계산 (LiDAR는 뒤축보다 lidar_x_offset 앞).
        목표점 거리는 steer lookahead 상한으로만 자르고 늘리지는 않음 (늘리면 좁은 곳에서 조향 부족).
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
        """조향 1차 저역통과(목표점이 한 빔씩 튀는 노이즈 제거) 후 서보 한계로 자름."""
        alpha = dt / (self.steer_tau + dt)
        self.steering_cmd += alpha * (target_angle - self.steering_cmd)
        self.steering_cmd = float(np.clip(
            self.steering_cmd, -self.max_right_steer, self.max_left_steer
        ))
        return self.steering_cmd

    def arc_horizon(self):
        """휩쓸림 검사 거리 [m] = max_speed에서의 정지 거리 + brake_margin."""
        return self.max_speed ** 2 / (2.0 * self.max_decel) + self.brake_margin

    def scan_points(self, data):
        """
        전체 스캔(300°) → 뒤축 기준 (x, y) 점 (휩쓸림 검사용).
        3빔 중앙값으로 한 빔짜리 튐 제거, 차체 안쪽 점(자기 차체 반사) 제외.
        """
        ranges = np.asarray(data.ranges, dtype=float)
        bad = ~np.isfinite(ranges) | (ranges <= max(float(data.range_min), 1e-3))
        ranges = np.where(bad, np.inf, ranges)
        if ranges.size >= 3:
            ranges[1:-1] = np.median(
                np.stack((ranges[:-2], ranges[1:-1], ranges[2:])), axis=0
            )

        angles = data.angle_min + np.arange(ranges.size) * data.angle_increment
        # 검사 거리 + 차체 대각선 너머는 어느 호로도 안 닿음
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
        """차체 사각형에서 가장 가까운 점까지 거리 [m]."""
        if x.size == 0:
            return np.inf
        dx = np.maximum(0.0, np.maximum(x - self.body_front, -self.body_rear - x))
        dy = np.maximum(0.0, np.abs(y) - self.car_half_width)
        return float(np.hypot(dx, dy).min())

    def arc_clearance(self, x, y, curvatures):
        """
        곡률마다, 그 곡률로 계속 갈 때 차체가 처음 점에 닿기까지 뒤축이 가는 호 길이 [m] (arc_horizon에서 자름).

        회전 중심 C = (0, R)에서 정지한 점은 반지름 rho를 유지하며 차 기준 앞에서 뒤로 돎.
        처음 닿는 곳은 안쪽 옆면 또는 앞 범퍼이고, 남은 거리 = R * (지금 각 - 닿는 각). 점마다 닫힌 식.

            안쪽 옆면에 닿는 각   acos((R - w) / rho)
            앞 범퍼에 닿는 각     asin(f / rho)
            안 닿는 경우          rho < R - w, 또는 진입각 < acos((R + w) / rho)

        이미 여유(body_margin) 띠 안에 있는 점은 여유 없이 검사 (벽에 붙었을 때 모든 조향이 막히는 것 방지).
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

        # 오른쪽 회전은 y를 뒤집어 왼쪽과 같은 식으로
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

        # 곡률이 거의 0이면 직선: 차폭 안 앞쪽 점까지 거리
        line = np.where((np.abs(y)[None, :] <= w) & (x > f), x - f, np.inf)
        straight = np.abs(kappa) < 1e-3
        free = np.where(straight, line, arc).min(axis=1)
        return np.minimum(free, horizon)

    def safe_steering(self, wanted, x, y, need):
        """
        원하는 조향의 호가 need [m]만큼 비어 있으면 그대로, 아니면 가장 가까운 안전한 조향.
        반환: (조향각, 그 호의 남은 거리).
        안전한 후보가 없으면 원하는 조향 유지 (가장 멀리 가는 호를 고르면 통로 반대쪽으로 꺾음). 감속은 속도 계산이 담당.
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
        세 한계 중 최솟값 [m/s] (min_speed~max_speed로 자름).

            제동:   v = sqrt(2 * a_decel * (남은 거리 - brake_margin))
            코너링: v = sqrt(a_lat * R),   R = L / tan|delta|
            조향:   |delta|가 steer_speed_limit에 가까울수록 max_speed → min_speed (제곱 곡선)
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

        # 조향 한계: 코너링 공식만으로는 이 차의 작은 조향각에서 충분히 감속하지 않음. 제곱이라 작은 조향은 거의 안 줄임
        limit = self.steer_speed_limit
        ratio = min(1.0, abs(steering_angle) / limit) ** 2 if limit > 0.0 else 1.0
        speed_by_steer = self.max_speed - (self.max_speed - self.min_speed) * ratio

        # 하한은 0이 아닌 min_speed (멈추면 스캔이 안 바뀌어 스스로 못 빠져나옴)
        return float(np.clip(
            min(speed_by_brake, speed_by_turn, speed_by_steer), self.min_speed, self.max_speed
        ))

    def limit_accel(self, target_speed, dt):
        """가속만 제한. 감속은 즉시 반영."""
        self.speed_cmd = float(min(
            target_speed, self.speed_cmd + self.max_accel * dt
        ))
        return self.speed_cmd

    def publish_drive(self, steering_angle, speed):
        """조향각과 속도를 /drive로 발행."""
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
        """직전 콜백과의 시간 간격 [s] (필터, 가속 제한용)."""
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.025 if self.prev_stamp is None else now - self.prev_stamp
        self.prev_stamp = now
        return float(np.clip(dt, 1e-3, 0.1))

    def front_window(self, data):
        """전방 FOV에 해당하는 원본 ranges 인덱스 (시작, 끝)."""
        half_fov = self.field_of_view / 2.0
        start_angle = max(float(data.angle_min), -half_fov)
        end_angle = min(float(data.angle_max), half_fov)

        lo = int(np.ceil((start_angle - data.angle_min) / data.angle_increment))
        hi = int(np.floor((end_angle - data.angle_min) / data.angle_increment)) + 1

        lo = int(np.clip(lo, 0, len(data.ranges)))
        hi = int(np.clip(hi, lo, len(data.ranges)))
        return lo, hi

    def front_clearance(self, proc, data, offset):
        """
        정면 ±front_probe_angle의 대표 거리 [m] (제동용). 하위 20 퍼센타일:
        한 빔은 노이즈에 약하고, 평균은 정면의 기둥 하나가 주변 먼 값에 묻힘.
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
        이번 스캔의 판단 과정을 RViz MarkerArray로 표시 (/gap_follow/markers, LiDAR 프레임).

          레이   초록 = Gap 후보, 주황 = 안전 문턱에 걸림, 빨강 = 버블이 지움
          원     노랑 = 목표점 lookahead, 파랑 = 조향 lookahead, 빨강 = 안전 문턱
          선     하늘 = Gap 양 끝, 보라 = 목표점(공 = Pure Pursuit 조준점), 흰색 = 정면 거리
          경로   지금 조향으로 갈 원호. 초록 = 비어 있음, 주황 = 차체가 닿는 곳에서 끊김
          글자   속도, 조향각, Gap 없음 여부

        구독자가 있을 때만, marker_period마다 한 번 생성 (/drive 발행 뒤라 제어 지연 없음).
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
        # 차체가 닿는 곳(뒤축 path_distance + 앞 범퍼)에서 끊음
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
        """/scan 한 번마다 Follow the Gap 한 번 수행 (모듈 설명의 1~10단계)."""

        if len(data.ranges) == 0 or data.angle_increment <= 0.0:
            return

        dt = self.tick()

        # --- 1~4. 전방 자르기, 정리, 모서리 확장, 평활화 (확장이 먼저) ---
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

        # select_view: Gap 선택용, 고정 상한이라 저속에서도 깊은 길과 막다른 길이 구분됨
        # target_view: 목표점용, lookahead 너머를 같은 값으로 눌러 뚫린 구역의 중앙을 고르게 함
        select_view = np.minimum(free, self.max_lookahead)
        target_view = np.minimum(free, lookahead)

        # --- 7. 문턱을 넘은 빔 중 최대 Gap ----------------------------
        # 휩쓸림 검사용 점 (Gap 가산점 판단과 10단계에 사용)
        points_x, points_y = self.scan_points(data)

        def reach(start, end):
            """이 Gap의 목표점으로 꺾을 때 호가 비어 있는 거리 [m]."""
            index = self.find_best_point(start, end, target_view)
            angle = data.angle_min + (offset + index) * data.angle_increment
            distance = min(float(proc[index]), lookahead) if proc[index] > 0.0 else lookahead
            curvature = np.tan(self.pure_pursuit(angle, distance)) / self.wheelbase
            return float(self.arc_clearance(points_x, points_y, [curvature])[0])

        gap_start, gap_end = self.find_max_gap(
            np.where(free >= threshold, select_view, 0.0), reach
        )

        # 후보가 없으면 문턱을 min_clearance까지만 낮춤
        if gap_end == gap_start and threshold > self.min_clearance:
            gap_start, gap_end = self.find_max_gap(
                np.where(free >= self.min_clearance, select_view, 0.0), reach
            )

        # --- 8. 목표점 -----------------------------------------------
        blocked = gap_end <= gap_start
        if blocked:
            # Gap 없음: 가장 열린 방향으로 최저 속도 주행, Gap이 보이면 바로 복귀
            self.get_logger().warn(
                '주행 가능한 Gap 없음: 최대 개방 방향으로 저속 주행',
                throttle_duration_sec=1.0
            )
            source = free if np.any(free > 0.0) else proc
            best_index = self.find_best_point(
                0, source.size, np.minimum(source, lookahead)
            )
            # 복귀 직후 낡은 방향에 가산점이 붙지 않게 기억하지 않음
            self.previous_best_index = None
        else:
            best_index = self.find_best_point(gap_start, gap_end, target_view)
            self.previous_best_index = best_index

        # --- 9. 조향 --------------------------------------------------
        # 전방 배열 인덱스 → 원본 LaserScan 각도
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
        # 바뀐 조향을 필터 상태에도 반영 (다음 스캔이 막힌 쪽에서 출발하지 않게)
        need = min(self.max_commit_distance,
                   max(self.min_commit_distance, self.speed_cmd * self.commit_time))
        steering_angle, path_distance = self.safe_steering(
            wanted_angle, points_x, points_y, need
        )
        self.steering_cmd = steering_angle

        # --- 11. 속도 -------------------------------------------------
        # 제동 거리 = 호의 남은 거리와 정면 거리 중 짧은 쪽 (호만 보면 비켜 선 장애물 앞에서 감속 안 함)
        # 코너링 한계는 원한 조향과 실제 조향 중 큰 쪽 (서보 한계로 잘린 각은 회전 반경을 크게 봄)
        front_distance = self.front_clearance(proc, data, offset)
        if blocked:
            target_speed = self.min_speed
        else:
            target_speed = self.determine_speed(
                min(path_distance, front_distance),
                max(abs(steering_angle), abs(requested_angle))
            )

        # 장애물을 바짝 지나면 caution_time 동안 감속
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
    """ReactiveFollowGap 노드 실행."""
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
