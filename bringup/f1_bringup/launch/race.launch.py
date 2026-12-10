"""전체 주행: 인지 + 판단 + 제어 (gap follow + 카메라 구간 차선 추종). 차량(또는 시뮬)은 먼저 따로 띄운다.

    # 시뮬: f1tenth_gym_ros를 먼저 띄운다
    ros2 launch f1_bringup race.launch.py mode:=sim
    ros2 launch f1_bringup race.launch.py mode:=sim camera:=true sim_floor:=/절대/경로/demo_track_floor.yaml

    # 실차: f1tenth_stack bringup을 먼저 띄운다 (camera:=true면 카메라 드라이버와 vesc_odom_node도)
    ros2 launch f1_bringup race.launch.py mode:=car camera:=true

인자
    mode          sim | car (필수). 차선 추종이 쓰는 odom이 달라진다
                  sim: /ego_racecar/odom (무게중심), car: /odom_corrected (뒤축, vesc_odom_node)
    gap_speed     gap follow 속도를 이 값 [m/s]로 고정 (min=max). 실차 기본 범위 0.7~1.5, 시뮬 기본 범위 1.7~4.5
    gap_max_speed gap follow 직선 최고 속도 [m/s]. 조향을 많이 할수록 gap_min_speed까지 줄인다. gap_speed가 있으면 무시
    gap_min_speed gap follow 최저 속도 [m/s] (실차 기본 0.7, 시뮬 기본 1.7). gap_speed가 있으면 무시
    gap_max_decel gap follow 감속 가정 [m/s^2]. 비우면 코드 기본 3.5 (car-lap3만 3.0)
    lane_slow_s   테이프가 이만큼 [s] 보이면 카메라 구간 앞 감속. 비우면 drive_selector.yaml 값 (car-lap3만 0.1)
    camera        true | false. 인지(lane_detection) + 차선 추종. 카메라 바닥 보정 전에는 false
    lane_straight_speed  카메라 구간에서 보이는 중앙선이 길고 곧을 때 속도 [m/s]. 비우면 끔 (커브와 같은 속도, 실차 1.0)
    image_topic   카메라 영상 토픽 (기본 /flir_camera/image_raw = spinnaker_camera_driver)
    sim_floor     mode:=sim camera:=true일 때 필수. 시뮬 맵과 같은 트랙의 *_floor.yaml (resources/maps/sim).
                  가상 카메라(f1_perception sim_camera_node)가 영상을 만들고, lane_detection의 바닥 보정과
                  차선 폭은 vehicle.yaml 카메라 장착값과 이 파일로 계산해 덮어쓴다
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 차선 추종 지연 보정용 odom (자주 오고 부드러운 것): 시뮬은 무게중심, 실차 VESC odom은 뒤축(base_link)
ODOM = {'sim': ('/ego_racecar/odom', 'cog'), 'car': ('/odom_corrected', 'rear_axle')}  # 실차: vesc_odom_node


def config(package, name):
    return os.path.join(get_package_share_directory(package), 'config', name)


def gap_speed_params(arg):
    """실차 및 실차 bag은 같은 저속 설정을 쓴다."""
    if arg['gap_speed']:
        speed = float(arg['gap_speed'])
        return {'max_speed': speed, 'min_speed': speed}
    params = {'min_speed': 0.7, 'max_speed': 1.5} if arg['mode'] == 'car' else {}
    for name, key in [('min_speed', 'gap_min_speed'), ('max_speed', 'gap_max_speed')]:
        if arg[key]:
            params[name] = float(arg[key])
    if params.get('min_speed', 1.7) > params.get('max_speed', 4.5):
        raise ValueError('gap_min_speed must be <= gap_max_speed')
    return params


def launch_setup(context):
    arg = {name: LaunchConfiguration(name).perform(context)
           for name in ('mode', 'camera', 'image_topic', 'sim_floor', 'gap_speed', 'gap_max_speed', 'gap_min_speed', 'drive_topic', 'camera_model', 'direction', 'lane_straight_speed', 'gap_max_decel', 'lane_slow_s', 'lane_obstacle')}
    if arg['mode'] not in ODOM:
        raise RuntimeError(f"mode는 sim 또는 car (지금 {arg['mode']!r})")
    vehicle = config('f1_bringup', 'vehicle.yaml')
    gap_params = gap_speed_params(arg)
    if arg['gap_max_decel']:
        gap_params['max_decel'] = float(arg['gap_max_decel'])
    selector = [config('f1_planning', 'drive_selector.yaml')]
    if arg['lane_slow_s']:
        selector.append({'lane_slow_s': float(arg['lane_slow_s'])})
    if arg['lane_obstacle']:                      # creative: 카메라 구간만, 차선 안 장애물 비켜 가기·정지
        selector.append({'obstacle_stop_m': float(arg['lane_obstacle']), 'camera_only': True})

    nodes = [
        # 제어: gap follow (수업 코드). /drive 대신 판단 노드에 낸다
        Node(package='gap_follow', executable='reactive_node.py', name='reactive_node', output='screen',
             parameters=[gap_params],
             remappings=[('/drive', '/control/gap_drive')]),
        # 판단: gap / 차선 추종 중 하나를 골라 /drive로
        Node(package='f1_planning', executable='drive_selector_node', name='drive_selector', output='screen',
             parameters=selector,
             remappings=[('/drive', arg['drive_topic'])]),
    ]
    if arg['camera'] == 'true':
        detection = [config('f1_perception', 'lane_detection.yaml')]
        if arg['camera_model'] == 'mlp' or (arg['camera_model'] == 'auto' and arg['mode'] == 'car'):
            detection.append({'model_path': config('f1_perception', 'tape_mlp.npz')})
        if arg['mode'] == 'sim':
            # 시뮬에는 카메라가 없다: 가상 카메라가 바닥 그림으로 영상을 만든다
            if not arg['sim_floor']:
                raise RuntimeError('mode:=sim camera:=true에는 sim_floor:=<..._floor.yaml>이 필요하다')
            from f1_perception.sim_camera_node import lane_detection_overrides
            detection.append(lane_detection_overrides(vehicle, config('f1_perception', 'camera_info.yaml'),
                                                      arg['sim_floor']))
            nodes.append(Node(package='f1_perception', executable='sim_camera_node', name='sim_camera',
                              output='screen',
                              parameters=[vehicle, config('f1_perception', 'sim_camera.yaml'),
                                          {'floor_yaml': arg['sim_floor']}],
                              remappings=[('/flir_camera/image_raw', arg['image_topic'])]))
        lane_params = {'odom_point': ODOM[arg['mode']][1]}
        if arg['direction'] == 'cw':      # 시계 방향: 2026-12-03 B_2에서 잘 돈 카메라 설정. ccw는 yaml 값 (B_5)
            detection.append({'view_max_m': 1.6, 'steady_center': False})
            lane_params['lookahead_m'] = 0.9
        if arg['mode'] == 'car':
            lane_params['speed_mps'] = 1.0
        if arg['lane_straight_speed']:
            lane_params['straight_speed_mps'] = float(arg['lane_straight_speed'])
        nodes += [
            Node(package='f1_perception', executable='lane_detection_node', name='lane_detection', output='screen',
                 parameters=detection,
                 remappings=[('/flir_camera/image_raw', arg['image_topic'])]),
            Node(package='f1_control', executable='lane_follow_node', name='lane_follow', output='screen',
                 parameters=[vehicle, config('f1_control', 'lane_follow.yaml'), lane_params],
                 remappings=[('/odom', ODOM[arg['mode']][0])]
                 # creative: 장애물을 비켜 가게 옮긴 중앙선을 따라간다 (lane_obstacle_node)
                 + ([('/perception/lane_center', '/perception/lane_center_avoid')] if arg['lane_obstacle'] else [])),
        ]
        if arg['lane_obstacle']:
            nodes.append(Node(package='f1_perception', executable='lane_obstacle_node', name='lane_obstacle',
                              output='screen',
                              parameters=[vehicle, config('f1_perception', 'lane_detection.yaml'),
                                          {'camera_info_path': config('f1_perception', 'camera_info.yaml')}],
                              remappings=[('/flir_camera/image_raw', arg['image_topic'])]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', description='sim | car'),
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument('image_topic', default_value='/flir_camera/image_raw'),
        DeclareLaunchArgument('camera_model', default_value='auto', choices=['auto', 'hsv', 'mlp']),
        DeclareLaunchArgument('drive_topic', default_value='/drive'),
        DeclareLaunchArgument('direction', default_value='ccw', choices=['cw', 'ccw'], description='트랙 방향: 카메라 구간 설정만 다르다'),
        DeclareLaunchArgument('sim_floor', default_value=''),
        DeclareLaunchArgument('gap_speed', default_value=''),
        DeclareLaunchArgument('gap_max_speed', default_value=''),
        DeclareLaunchArgument('gap_min_speed', default_value=''),
        DeclareLaunchArgument('lane_straight_speed', default_value=''),
        DeclareLaunchArgument('gap_max_decel', default_value=''),
        DeclareLaunchArgument('lane_slow_s', default_value=''),
        DeclareLaunchArgument('lane_obstacle', default_value='', description='creative: 카메라 차선 안 장애물 정지 거리 [m]. 비우면 끔'),
        OpaqueFunction(function=launch_setup),
    ])
