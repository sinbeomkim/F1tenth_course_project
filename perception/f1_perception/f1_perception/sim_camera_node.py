#!/usr/bin/env python3
"""
시뮬 전용 가상 카메라: 시뮬 차 위치에서 차 카메라에 찍힐 바닥 영상을 계산해 낸다.

입력   /ego_racecar/odom         nav_msgs/Odometry   시뮬 차 위치 (무게중심)
출력   /flir_camera/image_raw    sensor_msgs/Image   bgr8, 카메라 내부값의 해상도 (실차 카메라와 같은 토픽)

f1tenth 시뮬은 2D라 카메라가 없다. 카메라 구간에서 보이는 건 평평한 바닥의 테이프뿐이라,
바닥 그림(맵 생성 스크립트의 *_floor.png)을 카메라 내부값·장착값으로 원근 투영하면 실제 카메라
영상과 같은 모양이 나온다 (평면 → 영상 호모그래피 한 번). 그래서 lane_detection_node(HSV)를
코드 수정 없이 시뮬에서 돌릴 수 있다.

    ros2 launch f1_bringup race.launch.py mode:=sim camera:=true sim_floor:=<..._floor.yaml>

덕트와 박스는 바닥 yaml의 pipes/boxes로 세워 바닥 위에 덧그린다 (먼 면부터, 카메라를 등진 면은 빼고).
덕트는 바닥에 눕힌 지름 pipe_diameter_m 원통(12각, 0.1 m마다 밝기를 바꿔 주름처럼, 끝은 어두운 구멍),
박스는 직육면체다. 그림자와 박스 무늬는 없다. 노란색이 아니라 lane_detection 결과에는 테이프를 가릴 때만
영향을 준다.

실제 카메라처럼 지연과 픽셀 잡음을 넣는다 (config/sim_camera.yaml, 0이면 끈다).
    지연  latency_s + 0~latency_jitter_s 전의 위치로 그리고, 시각 도장은 그 위치의 시각(찍은 순간)으로 찍는다
    잡음  표준편차 noise_std인 가우스 잡음. 매 장 새로 만들면 1920x1200에서 약 24 ms라 미리 만든 몇 장을 무작위로 돌려 쓴다

못 하는 것: 조명·반사·그림자, 노출 변화, 렌즈 왜곡. 그래서 HSV 범위가 시연장에서 맞는지는 실제 카메라
사진으로 본다 (docs/calibration.md 3장).
"""

import os
from collections import deque

import cv2
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image

# lane_detection 바닥 보정에 쓰는 base_link 바닥 4점 [x, y] (보이는 곳에 넓게)
CALIB_GROUND = [0.8, 0.3, 0.8, -0.3, 1.6, -0.6, 1.6, 0.6]
PIPE_BGR, BOX_BGR = (210, 210, 215), (30, 120, 240)   # 은색 덕트, 주황 박스 (HSV H 약 13: 노랑 아님)
HOLE_BGR = (35, 35, 35)       # 덕트 끝 구멍 (속이 비었다)
DUCT_SIDES = 12               # 원통을 이만큼의 면으로 나눈다 (짝수)
RIB = 0.88                    # 덕트 0.1 m 조각을 하나 걸러 이만큼 어둡게 (주름관 띠)
LIGHT = np.array([0.4, 0.3, 0.85]) / np.linalg.norm([0.4, 0.3, 0.85])   # 면 밝기를 정하는 빛 방향 (맵 좌표)
NEAR_M, FAR_M = 0.05, 8.0     # 이보다 가깝거나(카메라 뒤 포함) 먼 면은 그리지 않는다


# =====================================================================
# 계산 (ROS 없음, test/test_sim_camera.py가 직접 부른다)
# =====================================================================

def load_yaml(path: str) -> dict:
    with open(path) as f:
        return yaml.safe_load(f)


def intrinsics(camera_info: dict):
    """ROS camera_info yaml (ost.yaml 형식) → K (3x3), (가로, 세로)."""
    K = np.array(camera_info['camera_matrix']['data'], float).reshape(3, 3)
    return K, (int(camera_info['image_width']), int(camera_info['image_height']))


def camera_rotation(pitch_down_rad: float) -> np.ndarray:
    """행이 카메라 축(x 오른쪽, y 아래, z 앞)을 base_link 좌표(x 앞, y 왼쪽, z 위)로 쓴 회전. roll·yaw 0."""
    c, s = np.cos(pitch_down_rad), np.sin(pitch_down_rad)
    return np.array([[0.0, -1.0, 0.0],
                     [-s, 0.0, -c],
                     [c, 0.0, -s]])


def base_floor_to_pixel(mount, K) -> np.ndarray:
    """base_link 바닥 점 (x, y, 1) → 픽셀 (동차) 호모그래피. mount = (앞 거리, 높이, 아래로 숙인 각 [rad])."""
    x, z, pitch = mount
    R = camera_rotation(pitch)
    return K @ np.column_stack([R[:, 0], R[:, 1], -R @ np.array([x, 0.0, z])])


def world_floor_to_pixel(base_pose, mount, K) -> np.ndarray:
    """맵 바닥 점 (X, Y, 1) → 픽셀. base_pose = 맵 좌표의 base_link (x, y, yaw)."""
    x, y, yaw = base_pose
    c, s = np.cos(yaw), np.sin(yaw)
    base_from_world = np.array([[c, s, -(c * x + s * y)],
                                [-s, c, s * x - c * y],
                                [0.0, 0.0, 1.0]])
    return base_floor_to_pixel(mount, K) @ base_from_world


def world_from_floor_px(floor_meta: dict, floor_height: int) -> np.ndarray:
    """바닥 그림 픽셀 (열, 행, 1) → 맵 좌표 (X, Y, 1). 그림의 행 0 = 맵 y가 가장 큰 쪽 (ROS 맵과 같다)."""
    res = float(floor_meta['resolution'])
    ox, oy = floor_meta['origin'][:2]
    return np.array([[res, 0.0, ox],
                     [0.0, -res, oy + (floor_height - 1) * res],
                     [0.0, 0.0, 1.0]])


def sky_rows(mount, K, height: int) -> np.ndarray:
    """바닥이 안 보이는(지평선 위) 행이 True. roll 0이라 지평선은 가로줄이다."""
    v = np.arange(height)
    return v <= K[1, 2] - K[1, 1] * np.tan(mount[2]) + 1.0


def cuboid_faces(bottom, height, keep_sides=(0, 1, 2, 3)):
    """바닥 사각형 4점 (순서대로 돌아가며) + 높이 → 면 목록 [(꼭짓점 4x3, 바깥 법선)]. 윗면과 keep_sides 옆면."""
    b = np.column_stack([np.asarray(bottom, float), np.zeros(4)])
    t = b + [0.0, 0.0, height]
    faces = [(t, np.array([0.0, 0.0, 1.0]))]
    center = b[:, :2].mean(axis=0)
    for i in keep_sides:
        j = (i + 1) % 4
        edge = b[j, :2] - b[i, :2]
        n = np.array([edge[1], -edge[0]]) / np.linalg.norm(edge)
        if n @ ((b[i, :2] + b[j, :2]) / 2 - center) < 0:
            n = -n
        faces.append((np.array([b[i], b[j], t[j], t[i]]), np.array([n[0], n[1], 0.0])))
    return faces


def duct_faces(line, diameter: float, sides: int = DUCT_SIDES):
    """바닥에 눕힌 원통(축 = line을 반지름 높이로 올린 선) → 면 목록 [(꼭짓점 4x3, 바깥 법선, 색)].
    이음매가 벌어지지 않게 점마다 앞뒤 방향의 평균으로 고리를 세운다. 양 끝은 구멍 색 원판(사각형 sides/2개)."""
    pts = np.asarray(line, float)
    pts = pts[np.r_[True, np.linalg.norm(np.diff(pts, axis=0), axis=1) > 1e-6]]
    if len(pts) < 2:
        return []
    r = diameter / 2
    seg = np.diff(pts, axis=0)
    seg /= np.linalg.norm(seg, axis=1, keepdims=True)
    tangent = np.vstack([seg[:1], seg[:-1] + seg[1:], seg[-1:]])
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    side = np.column_stack([-tangent[:, 1], tangent[:, 0], np.zeros(len(pts))])
    up = np.array([0.0, 0.0, 1.0])
    theta = 2 * np.pi * np.arange(sides) / sides
    axis = np.column_stack([pts, np.full(len(pts), r)])
    ring = axis[:, None] + r * (np.cos(theta)[None, :, None] * side[:, None] + np.sin(theta)[:, None] * up)
    mid = theta + np.pi / sides
    faces = []
    for k in range(len(pts) - 1):
        color = np.array(PIPE_BGR) * (RIB if k % 2 else 1.0)
        for j in range(sides):
            i = (j + 1) % sides
            normal = np.cos(mid[j]) * (side[k] + side[k + 1]) / 2 + np.sin(mid[j]) * up
            faces.append((np.array([ring[k, j], ring[k + 1, j], ring[k + 1, i], ring[k, i]]),
                          normal / np.linalg.norm(normal), color))
    for end, outward in ((0, -tangent[0]), (-1, tangent[-1])):
        for j in range(0, sides, 2):
            quad = [axis[end], ring[end, j], ring[end, (j + 1) % sides], ring[end, (j + 2) % sides]]
            faces.append((np.array(quad), np.array([outward[0], outward[1], 0.0]), np.array(HOLE_BGR, float)))
    return faces


def obstacle_faces(floor_meta: dict):
    """바닥 yaml의 덕트·박스 → (꼭짓점 F×4×3, 법선 F×3, 색 F×3)."""
    faces, colors = [], []
    for line in floor_meta.get('pipes', []):
        for verts, normal, color in duct_faces(line, float(floor_meta.get('pipe_diameter_m', 0.3))):
            faces.append((verts, normal))
            colors.append(color)
    for corners in floor_meta.get('boxes', []):
        for f in cuboid_faces(corners, float(floor_meta.get('box_height_m', 0.4))):
            faces.append(f)
            colors.append(BOX_BGR)
    if not faces:
        return np.zeros((0, 4, 3)), np.zeros((0, 3)), np.zeros((0, 3))
    verts = np.array([v for v, _ in faces])
    normals = np.array([n for _, n in faces])
    shade = 0.55 + 0.45 * np.clip(normals @ LIGHT, 0.0, None)
    return verts, normals, np.array(colors, float) * shade[:, None]


def camera_in_world(base_pose, mount):
    """(맵 → 카메라 회전 3x3, 맵 좌표 카메라 위치 3)."""
    x, y, yaw = base_pose
    c, s = np.cos(yaw), np.sin(yaw)
    base_from_world = np.array([[c, s, 0.0], [-s, c, 0.0], [0.0, 0.0, 1.0]])
    position = np.array([x + mount[0] * c, y + mount[0] * s, mount[1]])
    return camera_rotation(mount[2]) @ base_from_world, position


def clip_near(poly: np.ndarray, near: float) -> np.ndarray:
    """카메라 좌표 다각형에서 z < near 부분을 잘라낸다 (카메라 옆·뒤로 걸친 파이프)."""
    out = []
    for i in range(len(poly)):
        a, b = poly[i], poly[(i + 1) % len(poly)]
        if a[2] >= near:
            out.append(a)
        if (a[2] >= near) != (b[2] >= near):
            out.append(a + (near - a[2]) / (b[2] - a[2]) * (b - a))
    return np.array(out)


def draw_faces(img, faces, base_pose, mount, K) -> None:
    """faces(obstacle_faces 결과)를 img 위에 먼 면부터 칠한다. 카메라를 등진 면, NEAR_M~FAR_M 밖, 영상 밖 면은 뺀다."""
    verts, normals, colors = faces
    if not len(verts):
        return
    R, cam = camera_in_world(base_pose, mount)
    centers = verts.mean(axis=1)
    keep = ((np.einsum('ij,ij->i', normals, cam - centers) > 0)
            & (np.hypot(*(centers[:, :2] - cam[:2]).T) < FAR_M))
    pc = (verts[keep] - cam) @ R.T                     # 카메라 좌표 (x 오른쪽, y 아래, z 앞)
    z = pc[:, :, 2]
    ahead = z.max(axis=1) >= NEAR_M
    pc, z, kept_colors = pc[ahead], z[ahead], colors[keep][ahead]
    whole = z.min(axis=1) >= NEAR_M                    # 다 카메라 앞인 면은 한꺼번에 투영한다
    uv = (pc @ K.T)[:, :, :2] / np.maximum(z, NEAR_M)[:, :, None]
    lo, hi = uv.min(axis=1), uv.max(axis=1)
    h, w = img.shape[:2]
    visible = ~whole | ((hi[:, 0] >= 0) & (lo[:, 0] < w) & (hi[:, 1] >= 0) & (lo[:, 1] < h))
    for i in np.argsort(-z.mean(axis=1)):              # 먼 면부터
        if not visible[i]:
            continue
        if whole[i]:
            face_uv = uv[i]
        else:
            poly = clip_near(pc[i], NEAR_M)
            face_uv = (poly @ K.T)[:, :2] / poly[:, 2:3]
        cv2.fillPoly(img, [np.round(face_uv).astype(np.int32)], tuple(float(c) for c in kept_colors[i]))


def render(floor_bgr, floor_meta, base_pose, mount, K, size, faces=None, sky_bgr=(180, 175, 170)) -> np.ndarray:
    """바닥 그림을 카메라 영상으로 + (faces가 있으면) 파이프·박스를 세워서 덧그린다.
    바닥 그림 밖은 그림 (0, 0) 픽셀 색(바닥색)으로 채운다."""
    H = world_floor_to_pixel(base_pose, mount, K) @ world_from_floor_px(floor_meta, floor_bgr.shape[0])
    border = tuple(int(c) for c in floor_bgr[0, 0])
    img = cv2.warpPerspective(floor_bgr, H, size, flags=cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=border)
    img[sky_rows(mount, K, size[1])] = sky_bgr
    if faces is not None:
        draw_faces(img, faces, base_pose, mount, K)
    return img


def noise_pool(shape, std: float, count: int = 4) -> list:
    """표준편차 std인 가우스 픽셀 잡음 count장 (int8). 3채널 배열은 1채널로 펴서 만든다
    (cv2.randn에 숫자 하나를 주면 첫 채널에만 들어간다)."""
    pool = []
    for _ in range(count):
        noise = np.empty(shape, np.int8)
        cv2.randn(noise.reshape(shape[0], -1), 0.0, std)
        pool.append(noise)
    return pool


def add_noise(img: np.ndarray, noise: np.ndarray) -> np.ndarray:
    """uint8 영상 + int8 잡음, 0~255로 잘라 uint8로."""
    return cv2.add(img, noise, dtype=cv2.CV_8U)


def pose_before(history, t: float):
    """(시각, 값) 기록(오래된 것부터)에서 시각 t 이하인 가장 최근 값. 전부 t보다 늦으면 가장 오래된 값."""
    for stamp, value in reversed(history):
        if stamp <= t:
            return value
    return history[0][1]


def calib_pixels(mount, K, ground=CALIB_GROUND) -> list:
    """lane_detection 바닥 보정의 calib_pixels: ground 4점이 이 가상 카메라에서 찍히는 픽셀 [u1, v1, ...]."""
    pts = np.column_stack([np.reshape(ground, (4, 2)), np.ones(4)]) @ base_floor_to_pixel(mount, K).T
    return [float(v) for v in (pts[:, :2] / pts[:, 2:]).ravel()]


def mount_from_vehicle(vehicle: dict) -> tuple:
    """vehicle.yaml(/**: ros__parameters) → (camera_x_m, camera_z_m, 아래로 숙인 각 [rad])."""
    p = vehicle['/**']['ros__parameters']
    return float(p['camera_x_m']), float(p['camera_z_m']), np.radians(float(p['camera_pitch_deg']))


def lane_detection_overrides(vehicle_yaml: str, camera_info_yaml: str, floor_yaml: str) -> dict:
    """시뮬에서 lane_detection에 덮어쓸 값: 가상 카메라의 바닥 보정, 이 트랙의 차선 폭. race.launch.py가 부른다."""
    K, _ = intrinsics(load_yaml(camera_info_yaml))
    mount = mount_from_vehicle(load_yaml(vehicle_yaml))
    return {'calib_pixels': calib_pixels(mount, K), 'calib_ground': list(CALIB_GROUND),
            'lane_width_m': float(load_yaml(floor_yaml)['lane_width_m'])}


# =====================================================================
# 노드
# =====================================================================

class SimCameraNode(Node):

    def __init__(self):
        super().__init__('sim_camera')
        share = get_package_share_directory('f1_perception')
        floor_yaml = self.declare_parameter('floor_yaml', '').value
        camera_info_yaml = self.declare_parameter(
            'camera_info_yaml', os.path.join(share, 'config', 'camera_info.yaml')).value
        rate_hz = float(self.declare_parameter('rate_hz', 20.0).value)
        # 지연·잡음 기본값은 0 (끔). launch가 config/sim_camera.yaml을 넘긴다
        self.latency = float(self.declare_parameter('latency_s', 0.0).value)
        self.jitter = float(self.declare_parameter('latency_jitter_s', 0.0).value)
        noise_std = float(self.declare_parameter('noise_std', 0.0).value)
        self.cog_x = float(self.declare_parameter('cog_x_m', 0.17145).value)
        # 기본값은 vehicle.yaml과 같게 둔다 (launch는 vehicle.yaml을 넘긴다)
        self.mount = (float(self.declare_parameter('camera_x_m', 0.255).value),
                      float(self.declare_parameter('camera_z_m', 0.24).value),
                      np.radians(float(self.declare_parameter('camera_pitch_deg', 25.0).value)))
        if not floor_yaml:
            self.get_logger().fatal('floor_yaml이 비어 있다 (맵 생성 스크립트의 *_floor.yaml)')
            raise SystemExit(1)

        self.floor_meta = load_yaml(floor_yaml)
        floor_png = os.path.join(os.path.dirname(floor_yaml), self.floor_meta['image'])
        self.floor = cv2.imread(floor_png, cv2.IMREAD_COLOR)
        if self.floor is None:
            self.get_logger().fatal(f'바닥 그림을 못 읽었다: {floor_png}')
            raise SystemExit(1)
        self.K, self.size = intrinsics(load_yaml(camera_info_yaml))
        self.faces = obstacle_faces(self.floor_meta)
        self.noise = noise_pool((self.size[1], self.size[0], 3), noise_std) if noise_std > 0 else []
        self.rng = np.random.default_rng()
        self.bridge = CvBridge()
        self.history = deque(maxlen=1000)       # (받은 시각 [s], odom). 시뮬 odom 수백 Hz에서 1초 이상

        self.pub = self.create_publisher(Image, '/flir_camera/image_raw', 1)
        self.create_subscription(Odometry, '/ego_racecar/odom', self.on_odom, 10)
        self.create_timer(1.0 / rate_hz, self.on_timer)

    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.history.append((self.now_s(), msg))

    def on_timer(self):
        if not self.history:
            return
        # 지연: 지금보다 latency(+무작위) 전의 위치로 그린다 = 그때 찍은 사진이 지금 도착
        odom = pose_before(self.history, self.now_s() - self.latency - self.rng.uniform(0.0, self.jitter))
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # 시뮬 odom은 무게중심이다. base_link(뒤축)는 cog_x_m만큼 뒤
        base = (p.x - self.cog_x * np.cos(yaw), p.y - self.cog_x * np.sin(yaw), yaw)
        img = render(self.floor, self.floor_meta, base, self.mount, self.K, self.size, self.faces)
        if self.noise:
            img = add_noise(img, self.noise[self.rng.integers(len(self.noise))])
        msg = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        msg.header.stamp = odom.header.stamp       # 찍은 순간
        msg.header.frame_id = 'camera'
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SimCameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
