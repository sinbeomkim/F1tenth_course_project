#!/usr/bin/env python3
"""
reactive_node.py 오프라인 회귀 테스트.

ROS 없이 f110_gym 물리엔진에 노드를 직접 물려서, 여러 출발점에서
정해진 시간 동안 달려 보고 충돌 여부를 센다. 시뮬을 한 번 띄워 눈으로
보는 것보다 훨씬 많은 경우를 몇십 초 만에 확인할 수 있다.

    python3 tools/sim_regression.py                  # 기본: obstacle, sim_map
    python3 tools/sim_regression.py --maps sim_map --seconds 30
    python3 tools/sim_regression.py --node /다른/경로/reactive_node.py
    python3 tools/sim_regression.py --perturb 0      # 흔들기 없이 빠르게
    python3 tools/sim_regression.py --set max_speed=5.0 --set side_margin=0.2
    python3 tools/sim_regression.py --fov-deg 180    # 다른 LiDAR FOV로

결과가 출발 조건에 민감하다(출발 방향 3.14159와 pi만 달라도 궤적이 갈린다).
그래서 각 출발점마다 방향을 조금씩 틀어 여러 번 달린다(--perturb).
CPU 코어 수만큼 병렬로 돌린다.

차량 제원, 라이다 FOV/빔 수/장착 위치, 물리 timestep은 f1tenth_gym_ros의
config/sim.yaml에서 읽는다. 시뮬레이터와 값이 어긋날 일이 없다.

노드의 차체 치수(뒤축-LiDAR 거리, 범퍼 위치)는 시뮬 차량에 맞춰 덮어쓴다
(match_vehicle). 시뮬은 고속에서 무게중심 기준으로 돌고 LiDAR를 무게중심에서
scan_distance_to_base_link만큼 앞에 둔다. 그래서 시뮬의 뒤축-LiDAR 거리는
0.275 + lr = 0.446 m로, 실차 값(0.275 m)과 다르다. 노드 기본값은 실차 기준이다.

실제 ROS 실행과 다른 점:
  - 제어 주기를 물리 step(timestep)마다 한 번으로 고정한다. 실제로는
    gym_bridge가 같은 스캔을 여러 번 보내고 통신 지연도 있다.
  - 그래서 여기서 통과해도 실제 시뮬에서 실패할 수 있다. 반대로 여기서
    실패하는 경우는 실제로도 거의 그대로 재현된다.

출발점이 벽에 붙어 있거나 정면이 막혀 있으면 시작 전에 건너뛴다.
하나라도 충돌하면 종료 코드 1을 돌려준다.
"""

import argparse
import ast
import importlib.util
import os
import sys
import types

import numpy as np
import yaml

SIM_ROOT = os.path.expanduser('~/f1sim_C/f1tenth_gym_ros')
NODE_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), '..', 'control', 'gap_follow', 'reactive_node.py'
)

# 맵별 출발점 (x, y, yaw). 양방향, 맵의 서로 다른 구간을 고루 섞었다.
STARTS = {
    'sim_map': [
        (4.0, 1.5, 0.0), (10.0, 1.3, 0.0), (12.5, 3.5, np.pi),
        (5.0, 7.1, np.pi), (6.0, 1.3, np.pi), (12.0, 3.4, 0.0),
        (5.0, 7.1, 0.0), (18.5, 4.0, -np.pi / 2),
    ],
    'obstacle': [
        (0.0, -0.18, 0.0), (-5.0, -0.54, 0.0), (-5.0, -0.54, np.pi),
        (-9.5, 0.14, 0.0), (5.0, 0.04, 0.0), (5.0, 0.04, np.pi),
        (0.0, 8.58, np.pi), (-7.0, 8.94, np.pi), (4.0, 8.58, 0.0),
        (9.36, 4.0, np.pi / 2), (9.36, 4.0, -np.pi / 2),
    ],
}


class SimClock:
    """노드의 get_clock()을 대신한다. 시뮬 시간으로 dt가 계산되게 한다."""

    t = 0.0

    def now(self):
        stamp = types.SimpleNamespace()
        stamp.nanoseconds = int(SimClock.t * 1e9)
        stamp.to_msg = lambda: None
        return stamp


def install_ros_stubs():
    """rclpy와 메시지 패키지를 흉내 낸다. 노드 코드는 한 줄도 안 바꾼다."""

    class Node:
        def __init__(self, name):
            self.published = []

        def declare_parameter(self, name, default):
            return types.SimpleNamespace(value=default)

        def create_subscription(self, *args, **kwargs):
            return None

        def create_publisher(self, *args, **kwargs):
            # 구독자 0명으로 보이게 해서 RViz 마커는 만들지도 않게 한다.
            node = self
            return types.SimpleNamespace(
                publish=lambda msg: node.published.append(msg),
                get_subscription_count=lambda: 0,
            )

        def get_clock(self):
            return SimClock()

        def get_logger(self):
            quiet = lambda *args, **kwargs: None  # noqa: E731
            return types.SimpleNamespace(warn=quiet, info=quiet, error=quiet)

    class AckermannDriveStamped:
        def __init__(self):
            self.header = types.SimpleNamespace(stamp=None, frame_id='')
            self.drive = types.SimpleNamespace(steering_angle=0.0, speed=0.0)

    names = [
        'rclpy', 'rclpy.node', 'rclpy.qos', 'sensor_msgs', 'sensor_msgs.msg',
        'nav_msgs', 'nav_msgs.msg', 'ackermann_msgs', 'ackermann_msgs.msg',
        'geometry_msgs', 'geometry_msgs.msg', 'std_msgs', 'std_msgs.msg',
        'visualization_msgs', 'visualization_msgs.msg',
    ]
    mods = {name: types.ModuleType(name) for name in names}
    mods['rclpy.node'].Node = Node
    mods['rclpy.qos'].qos_profile_sensor_data = None
    mods['sensor_msgs.msg'].LaserScan = object
    mods['nav_msgs.msg'].Odometry = object
    mods['ackermann_msgs.msg'].AckermannDriveStamped = AckermannDriveStamped
    mods['geometry_msgs.msg'].Point = object
    mods['std_msgs.msg'].ColorRGBA = object
    mods['visualization_msgs.msg'].Marker = object
    mods['visualization_msgs.msg'].MarkerArray = object
    sys.modules.update(mods)


def load_node(path, serial=[0]):
    """노드 파일을 매번 새 모듈로 읽어 상태가 이전 실행과 섞이지 않게 한다."""
    install_ros_stubs()
    serial[0] += 1
    spec = importlib.util.spec_from_file_location(f'reactive_{serial[0]}', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.ReactiveFollowGap()


def load_sim_config(sim_root, fov_deg=None, beams=None):
    with open(os.path.join(sim_root, 'config', 'sim.yaml')) as f:
        params = yaml.safe_load(f)['bridge']['ros__parameters']
    cfg = {
        'vehicle': params['vehicle'],
        'fov': float(params['scan_fov']),
        'beams': int(params['scan_beams']),
        'lidar_dist': float(params['scan_distance_to_base_link']),
        'timestep': float(params['timestep']),
    }
    if fov_deg is not None:
        # 빔 간격은 sim.yaml 그대로 두고 FOV만 바꾼다.
        increment = cfg['fov'] / cfg['beams']
        cfg['fov'] = np.deg2rad(fov_deg)
        cfg['beams'] = int(round(cfg['fov'] / increment))
    if beams is not None:
        cfg['beams'] = beams
    return cfg


def match_vehicle(node, cfg):
    """노드의 차체 치수를 시뮬 차량에 맞춘다 (모듈 설명 참고)."""
    vehicle = cfg['vehicle']
    lr = float(vehicle['lr'])
    half_length = float(vehicle['length']) / 2.0
    node.wheelbase = float(vehicle['lf']) + lr
    node.car_half_width = float(vehicle['width']) / 2.0
    node.lidar_x_offset = cfg['lidar_dist'] + lr
    node.body_front = lr + half_length
    node.body_rear = half_length - lr


def apply_overrides(node, overrides):
    """--set NAME=VALUE를 노드 속성에 덮어쓴다. 없는 이름이면 오타로 보고 멈춘다."""
    for item in overrides:
        name, _, text = item.partition('=')
        if not hasattr(node, name):
            raise SystemExit(f'--set: 노드에 {name} 속성이 없습니다')
        setattr(node, name, ast.literal_eval(text))


def make_env(map_base, cfg):
    import gym
    return gym.make(
        'f110_gym:f110-v0', map=map_base, map_ext='.png', num_agents=1,
        timestep=cfg['timestep'], params=cfg['vehicle'],
        num_beams=cfg['beams'], scan_fov=cfg['fov'],
        lidar_dist=cfg['lidar_dist'],
    )


def start_is_valid(scan, cfg):
    """차체가 벽에 닿아 있거나 정면 1 m 안이 막힌 출발점은 쓰지 않는다."""
    center = cfg['beams'] // 2
    front = scan[center - 10:center + 11]
    return scan.min() > 0.25 and np.median(front) > 1.0


def run_once(node_path, env, cfg, pose, seconds, overrides=()):
    """한 출발점에서 seconds 동안 달린다. (충돌 여부, 시각, 주행거리, 최소 벽거리)."""
    node = load_node(node_path)
    match_vehicle(node, cfg)
    apply_overrides(node, overrides)
    obs, *_ = env.reset(np.array([pose]))
    scan0 = np.asarray(obs['scans'][0])
    if not start_is_valid(scan0, cfg):
        return None

    inc = cfg['fov'] / cfg['beams']
    dist = 0.0
    min_wall = np.inf
    prev_xy = (obs['poses_x'][0], obs['poses_y'][0])
    steps = int(seconds / cfg['timestep'])
    for k in range(steps):
        SimClock.t = k * cfg['timestep']
        ranges = np.asarray(obs['scans'][0])
        min_wall = min(min_wall, float(ranges.min()))
        node.lidar_callback(types.SimpleNamespace(
            ranges=list(ranges), angle_min=-cfg['fov'] / 2,
            angle_max=cfg['fov'] / 2, angle_increment=inc, range_min=0.0,
            range_max=30.0, header=None,
        ))
        drive = node.published[-1].drive
        obs, *_ = env.step(np.array([[drive.steering_angle, drive.speed]]))

        xy = (obs['poses_x'][0], obs['poses_y'][0])
        dist += float(np.hypot(xy[0] - prev_xy[0], xy[1] - prev_xy[1]))
        prev_xy = xy
        if obs['collisions'][0]:
            return True, SimClock.t, dist, min_wall, xy
    return False, seconds, dist, min_wall, prev_xy


_ENVS = {}


def _job(job):
    """병렬 작업 하나. 프로세스마다 맵별 env를 한 번만 만든다."""
    node_path, sim_root, map_name, pose, seconds, fov_deg, beams, overrides = job
    cfg = load_sim_config(sim_root, fov_deg, beams)
    if map_name not in _ENVS:
        _ENVS[map_name] = make_env(os.path.join(sim_root, 'maps', map_name), cfg)
    return map_name, pose, run_once(
        node_path, _ENVS[map_name], cfg, list(pose), seconds, overrides
    )


def main():
    import multiprocessing as mp

    parser = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    parser.add_argument('--node', default=os.path.abspath(NODE_PATH))
    parser.add_argument('--sim-root', default=SIM_ROOT)
    parser.add_argument('--maps', nargs='+', default=['obstacle', 'sim_map'])
    parser.add_argument('--seconds', type=float, default=60.0)
    parser.add_argument('--perturb', type=int, default=2,
                        help='출발점마다 방향을 ±0.03 rad씩 틀어 추가로 달릴 횟수 쌍')
    parser.add_argument('--fov-deg', type=float, default=None,
                        help='LiDAR FOV [deg]. 빔 간격은 sim.yaml 그대로 (기본: sim.yaml)')
    parser.add_argument('--beams', type=int, default=None,
                        help='LiDAR 빔 수 (기본: sim.yaml)')
    parser.add_argument('--jobs', type=int, default=None,
                        help='병렬 프로세스 수 (기본: CPU 코어 수). 시뮬을 같이 띄울 땐 줄인다')
    parser.add_argument('--set', dest='overrides', action='append', default=[],
                        metavar='NAME=VALUE',
                        help='노드 속성 덮어쓰기, 여러 번 가능 (예: --set max_speed=5.0)')
    args = parser.parse_args()

    cfg = load_sim_config(args.sim_root, args.fov_deg, args.beams)
    print(f'LiDAR {np.degrees(cfg["fov"]):.0f}도 / {cfg["beams"]}빔'
          + (f'  덮어쓰기: {" ".join(args.overrides)}' if args.overrides else ''))

    yaw_offsets = [0.0]
    for k in range(1, args.perturb + 1):
        yaw_offsets += [0.03 * k, -0.03 * k]

    jobs = [
        (args.node, args.sim_root, map_name, (x, y, yaw + dyaw), args.seconds,
         args.fov_deg, args.beams, tuple(args.overrides))
        for map_name in args.maps
        for x, y, yaw in STARTS[map_name]
        for dyaw in yaw_offsets
    ]
    with mp.Pool(args.jobs) as pool:
        outputs = pool.map(_job, jobs, chunksize=1)

    total_crashes = 0
    for map_name in args.maps:
        results = [(p, r) for m, p, r in outputs if m == map_name and r is not None]
        skipped = [p for m, p, r in outputs if m == map_name and r is None]
        crashes = [(p, r) for p, r in results if r[0]]
        total_crashes += len(crashes)
        dists = [r[2] for _, r in results]
        times = [r[1] for _, r in results]
        walls = [r[3] for _, r in results]
        print(
            f'[{map_name}] 충돌 {len(crashes)}/{len(results)}  '
            f'평균 주행 {np.mean(dists):.0f} m  평균 속도 {sum(dists) / sum(times):.2f} m/s  '
            f'최소 벽거리 {min(walls):.2f} m'
            + (f'  (출발점 {len(skipped)}개 건너뜀)' if skipped else '')
        )
        for pose, (_, t, _, _, xy) in crashes:
            start = tuple(round(float(v), 2) for v in pose)
            print(f'    출발 {start}: {t:.1f} s에 ({xy[0]:.2f}, {xy[1]:.2f})에서 충돌')

    sys.exit(1 if total_crashes else 0)


if __name__ == '__main__':
    main()
