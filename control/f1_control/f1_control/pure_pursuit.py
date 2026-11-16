"""raceline_follow와 lane_follow가 같이 쓰는 Pure Pursuit 계산. ROS 없음.

좌표는 base_link(뒷바퀴 축 중심) 기준, x 앞, y 왼쪽 [m]. Pure Pursuit 공식이 뒤축 기준이다.
목표 방향을 그대로 조향각으로 쓰면 감쇠 없는 P 제어라 속도를 올리면 좌우로 흔들린다
(gap_follow/reactive_node.py pure_pursuit 설명). 목표점까지 거리(lookahead)를 늘릴수록 부드러워진다.
조향 한계는 자르지 않는다. 실차에서는 VESC가 서보 범위로 자른다.
"""

import numpy as np


def steering(x_m: float, y_m: float, wheelbase_m: float) -> float:
    """뒤축 기준 목표점 (x, y)를 지나는 원호의 조향각 [rad]."""
    curvature = 2.0 * y_m / max(x_m * x_m + y_m * y_m, 1e-6)
    return float(np.arctan(wheelbase_m * curvature))


def to_body(points: np.ndarray, x_m: float, y_m: float, yaw_rad: float) -> np.ndarray:
    """맵 좌표 점 (N, 2)를 차(뒤축) 기준 좌표로."""
    c, s = np.cos(yaw_rad), np.sin(yaw_rad)
    dx, dy = points[:, 0] - x_m, points[:, 1] - y_m
    return np.stack([c * dx + s * dy, -s * dx + c * dy], axis=1)


def point_at_distance(points: np.ndarray, distance_m: float) -> tuple:
    """뒤축 기준 경로 점들 중 뒤축에서 거리가 distance_m에 가장 가까운 점 (x, y)."""
    i = int(np.argmin(np.abs(np.hypot(points[:, 0], points[:, 1]) - distance_m)))
    return float(points[i, 0]), float(points[i, 1])
