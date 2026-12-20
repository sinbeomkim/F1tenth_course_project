"""주행 노드 전체: 인지 + 판단 + 제어 (gap follow + 카메라 구간 차선 추종). 차량 또는 시뮬은 먼저 실행.

    # 시뮬: f1tenth_gym_ros 먼저 실행
    ros2 launch f1_bringup race.launch.py mode:=sim
    ros2 launch f1_bringup race.launch.py mode:=sim camera:=true sim_floor:=/절대/경로/demo_track_floor.yaml

    # 실차: car.launch.py가 차량 드라이버, 카메라, vesc_odom_node와 함께 이 launch 실행
    ros2 launch f1_bringup race.launch.py mode:=car camera:=true

인자
    mode          sim | car (필수). 차선 추종 odom: sim /ego_racecar/odom (무게중심), car /odom_corrected (뒤축)
    gap_speed     gap follow 고정 속도 [m/s] (min = max). 기본 범위: 실차 0.7~1.5, 시뮬 1.7~4.5
    gap_max_speed gap follow 최고 속도 [m/s]. 조향할수록 gap_min_speed까지 감속. gap_speed가 있으면 무시
    gap_min_speed gap follow 최저 속도 [m/s]. gap_speed가 있으면 무시
    gap_max_decel gap follow 감속도 가정 [m/s^2]. 비우면 코드 기본 3.5
    lane_slow_s   테이프가 이만큼 [s] 보이면 카메라 구간 앞 감속. 비우면 drive_selector.yaml 값
    camera        true | false. 인지(lane_detection) + 차선 추종
    camera_model  auto | hsv | mlp. 테이프 마스크 방식 (auto = 실차 mlp, 시뮬 hsv)
    lane_straight_speed  카메라 구간 곧은 곳 속도 [m/s]. 비우면 끔 (커브와 같은 속도, 실차 1.0)
    lane_obstacle 창의·도전: 차선 안 장애물 정지 거리 [m]. 주면 lane_obstacle_node 실행, 카메라 구간만 주행
    image_topic   카메라 영상 토픽 (기본 /flir_camera/image_raw)
    sim_floor     mode:=sim camera:=true일 때 필수. 시뮬 맵과 같은 트랙의 *_floor.yaml (tools/sim).
                  가상 카메라(sim_camera_node)가 영상을 만들고, lane_detection 바닥 보정은 vehicle.yaml 장착값과 이 파일로 계산
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 차선 추종 지연 보정용 odom (토픽, 기준점): 시뮬은 무게중심, 실차 vesc_odom_node는 뒤축
ODOM = {'sim': ('/ego_racecar/odom', 'cog'), 'car': ('/odom_corrected', 'rear_axle')}


def config(package, name):
    return os.path.join(get_package_share_directory(package), 'config', name)


def gap_speed_params(arg):
    """gap follow 속도 파라미터. 실차(및 실차 bag)는 저속 기본값."""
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
    if arg['lane_obstacle']:                      # 창의·도전: 카메라 구간만, 차선 안 장애물 회피·정지
        selector.append({'obstacle_stop_m': float(arg['lane_obstacle']), 'camera_only': True})

    nodes = [
        # 제어: gap follow. /drive 대신 판단 노드로
        Node(package='gap_follow', executable='reactive_node.py', name='reactive_node', output='screen',
             parameters=[gap_params],
             remappings=[('/drive', '/control/gap_drive')]),
        # 판단: gap / 차선 추종 중 하나를 /drive로
        Node(package='f1_planning', executable='drive_selector_node', name='drive_selector', output='screen',
             parameters=selector,
             remappings=[('/drive', arg['drive_topic'])]),
    ]
    if arg['camera'] == 'true':
        detection = [config('f1_perception', 'lane_detection.yaml')]
        if arg['camera_model'] == 'mlp' or (arg['camera_model'] == 'auto' and arg['mode'] == 'car'):
            detection.append({'model_path': config('f1_perception', 'tape_mlp.npz')})
        if arg['mode'] == 'sim':
            # 시뮬: 가상 카메라가 바닥 그림으로 영상 생성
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
        if arg['direction'] == 'cw':      # 시계 방향용 카메라 설정 (ccw는 yaml 값)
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
                 # 창의·도전: lane_obstacle_node가 옮긴 회피 중앙선 추종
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
