#!/usr/bin/env python3
"""
로컬라이제이션(맵 만들기): 저속 주행 중 인지가 찾은 차선을 SLAM 맵에 벽으로 그려 넣는다.

입력   /perception/lane_center   nav_msgs/Path       차선 중앙선 (base_link 기준)
       /pf/pose/odom             nav_msgs/Odometry   맵 위 차 위치 (particle filter, LiDAR 위치 기준)
출력   <output_prefix>.pgm/.yaml  양옆 테이프를 벽(검정)으로 칠한 맵. save_period_s마다, 끝낼 때 저장

카메라 구간은 벽이 없어 라이다 SLAM 맵에 경계가 안 찍힌다. 레이스라인 도구는 닫힌 트랙이
필요해서, 차선 양옆(중앙선 ± 차선 폭/2)을 맵 좌표로 옮겨 누적하고 min_hits번 이상 찍힌 칸을 칠한다.

차 위치는 TF가 아니라 /pf/pose/odom에서 받는다. particle filter는 TF를 '/map' → '/laser'(앞에 '/')로
따로 내서 map → base_link를 TF로 찾을 수 없기 때문이다.

shortcut: 영상 시각의 위치가 아니라 가장 최근 위치를 쓴다. 0.5 m/s, 지연 50 ms면 약 2.5 cm 밀린다.
그래서 저속으로 돈다. 더 빨리 돌아야 하면 위치 기록을 두고 영상 시각으로 보간한다.

만든 맵은 **레이스라인 계산용**이다. 위치추정에는 원본 맵을 쓴다. 라이다에 안 보이는 테이프가
위치추정 맵에 있으면 그 자리에서 반사를 기대하다가 위치가 틀어진다.
"""

import os

import cv2
from nav_msgs.msg import Path
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import yaml


# =====================================================================
# 계산 (ROS 없음, test/test_tape_mapping.py가 직접 부른다)
# =====================================================================

def lane_edges(center: np.ndarray, lane_width_m: float) -> np.ndarray:
    """
    중앙선 점 (N, 2)에서 양옆 테이프 점 (2N, 2).
    shortcut: y만 ± 폭/2로 옮긴다 (선에 수직이 아니다). 20° 기운 선에서 약 3 cm 틀린다.
    급커브 맵이 번지면 중앙선 접선에 수직으로 옮기도록 바꾼다.
    """
    half = np.array([0.0, lane_width_m / 2.0])
    return np.vstack([center + half, center - half])


def to_map(points: np.ndarray, x_m: float, y_m: float, yaw_rad: float) -> np.ndarray:
    """차 기준 점 (N, 2)를 차 위치 (x, y, yaw)로 맵 좌표로 옮긴다."""
    c, s = np.cos(yaw_rad), np.sin(yaw_rad)
    return np.stack([x_m + c * points[:, 0] - s * points[:, 1],
                     y_m + s * points[:, 0] + c * points[:, 1]], axis=1)


class TapeGrid:
    """map_server 형식(yaml + pgm) 맵 위의 테이프 적중 횟수."""

    def __init__(self, map_yaml_path: str):
        with open(map_yaml_path) as f:
            self.meta = yaml.safe_load(f)
        image_path = os.path.join(os.path.dirname(os.path.abspath(map_yaml_path)), self.meta['image'])
        self.image = cv2.imread(image_path, cv2.IMREAD_GRAYSCALE)
        if self.image is None:
            raise ValueError(f'맵 이미지를 못 읽음: {image_path}')
        ox, oy, oyaw = (float(v) for v in self.meta['origin'])
        if abs(oyaw) > 1e-6:
            raise ValueError('origin yaw가 0이 아닌 맵은 지원하지 않는다')
        self.origin, self.res = (ox, oy), float(self.meta['resolution'])
        self.hits = np.zeros(self.image.shape, np.int32)

    def add(self, points_map: np.ndarray) -> int:
        """맵 좌표 점을 칸에 누적한다. 맵 안에 들어간 점 수를 돌려준다."""
        h, w = self.hits.shape
        cols = np.floor((points_map[:, 0] - self.origin[0]) / self.res).astype(int)
        rows = h - 1 - np.floor((points_map[:, 1] - self.origin[1]) / self.res).astype(int)
        inside = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        np.add.at(self.hits, (rows[inside], cols[inside]), 1)
        return int(np.count_nonzero(inside))

    def save(self, prefix: str, min_hits: int, thickness_px: int) -> int:
        """min_hits번 이상 찍힌 칸을 점유(검정)로 칠해 prefix.pgm/.yaml로 쓴다. 칠한 칸 수를 돌려준다."""
        tape = (self.hits >= min_hits).astype(np.uint8)
        if thickness_px > 1:
            tape = cv2.dilate(tape, np.ones((thickness_px, thickness_px), np.uint8))
        image = self.image.copy()
        image[tape > 0] = 255 if int(self.meta.get('negate', 0)) else 0
        os.makedirs(os.path.dirname(os.path.abspath(prefix)), exist_ok=True)
        cv2.imwrite(prefix + '.pgm', image)
        with open(prefix + '.yaml', 'w') as f:
            yaml.safe_dump(dict(self.meta, image=os.path.basename(prefix) + '.pgm'), f, sort_keys=False)
        return int(np.count_nonzero(self.hits >= min_hits))


# =====================================================================
# 노드
# =====================================================================

PARAMS = {
    'map_yaml_path': '',
    'output_prefix': '',            # 비우면 <맵>_tape
    'lane_width_m': 0.80,           # 인지 설정(lane_detection.yaml)의 값을 launch가 넘긴다
    'min_hits': 3,
    'line_thickness_px': 2,
    'save_period_s': 5.0,
    'lidar_x_m': 0.275,             # 뒤축 → LiDAR. bringup/f1_bringup/config/vehicle.yaml에서 온다
    'pose_max_age_s': 0.2,          # 이보다 오래된 위치로는 칠하지 않는다
}


class TapeMappingNode(Node):

    def __init__(self):
        super().__init__('tape_mapping')
        self.p = {name: type(default)(self.declare_parameter(
            name, default, ParameterDescriptor(dynamic_typing=True)).value) for name, default in PARAMS.items()}
        if not self.p['map_yaml_path']:
            self.get_logger().fatal('map_yaml_path가 비어 있다 (SLAM으로 저장한 맵의 yaml 절대 경로)')
            raise SystemExit(1)
        self.prefix = self.p['output_prefix'] or os.path.splitext(self.p['map_yaml_path'])[0] + '_tape'
        self.grid = TapeGrid(self.p['map_yaml_path'])
        self.frames = 0
        self.pose = None                # (pose 메시지, 받은 시각)
        self.create_subscription(Odometry, '/pf/pose/odom', lambda msg: setattr(self, 'pose', (msg, self.now_s())), 10)
        self.create_subscription(Path, '/perception/lane_center', self.on_lane, 10)
        self.create_timer(self.p['save_period_s'], self.save)
        self.get_logger().info(f'저장 위치: {self.prefix}.pgm/.yaml')

    def on_lane(self, msg):
        if self.pose is None or self.now_s() - self.pose[1] > self.p['pose_max_age_s']:
            self.get_logger().warn('위치(/pf/pose/odom)가 없거나 오래됨, 건너뜀', throttle_duration_sec=2.0)
            return
        pos, q = self.pose[0].pose.pose.position, self.pose[0].pose.pose.orientation
        yaw = np.arctan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        x, y = pos.x - self.p['lidar_x_m'] * np.cos(yaw), pos.y - self.p['lidar_x_m'] * np.sin(yaw)   # LiDAR → 뒤축
        center = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses])
        if len(center):
            self.grid.add(to_map(lane_edges(center, self.p['lane_width_m']), x, y, yaw))
            self.frames += 1

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def save(self):
        cells = self.grid.save(self.prefix, self.p['min_hits'], self.p['line_thickness_px'])
        self.get_logger().info(f'저장: 테이프 칸 {cells}개, 사용한 프레임 {self.frames}개')


def main(args=None):
    rclpy.init(args=args)
    node = TapeMappingNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
