"""실차 한 번에: 차량 드라이버(f1tenth_stack) + 카메라 + 바퀴 odom + 주행(race.launch.py) [+ 녹화].

    ros2 launch f1_bringup car.launch.py                        # gap follow 직선 1.5, 조향할수록 0.7까지 감속 + 카메라 구간 차선 추종
    ros2 launch f1_bringup car.launch.py record:=lap1           # 같이 녹화 (~/bags/lane_<날짜시간>_lap1, 60초마다 나눔)
    ros2 launch f1_bringup car.launch.py gap_speed:=2.0         # gap follow 속도 2.0 고정
    ros2 launch f1_bringup car.launch.py gap_max_speed:=3.0     # 직선 최고 속도만 바꾸기
    ros2 launch f1_bringup car.launch.py lane_straight_speed:=1.4   # 카메라 구간 직선에서만 1.4 (커브·출구는 1.0)
    ros2 launch f1_bringup car.launch.py camera:=false          # 카메라 없이 gap follow만
    ros2 launch f1_bringup car.launch.py camera_model:=hsv      # 테이프 찾기를 HSV 색 규칙으로 (기본 auto = 실차는 학습 모델 tape_mlp.npz)
    ros2 launch f1_bringup car.launch.py camera_driver:=false   # 카메라 드라이버를 따로 띄워 둔 경우
    ros2 launch f1_bringup car.launch.py joy_config:=$HOME/bags/joy_slow.yaml   # 수동(LB) 최고 속도를 낮춘 조이스틱 설정

f110 대신 이것만 띄운다 (f110을 같이 띄우면 VESC·LiDAR를 두 번 연다). 카메라·LiDAR를 따로 띄워 뒀으면 먼저 끈다.
조이스틱: RB를 누르고 있는 동안만 자율 주행, 떼면 선다. LB는 수동.
VESC 값은 이 패키지 config/vesc.yaml, LiDAR는 config/lidar.yaml (300°).
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CAMERA_SERIAL = "'25320911'"   # Spinnaker 시리얼 (USB iSerial 01825DCF가 아니다). 따옴표까지 값이다
RECORD_TOPICS = [
    '/flir_camera/image_raw', '/flir_camera/camera_info', '/flir_camera/meta', '/tf_static',
    '/scan', '/odom', '/odom_corrected', '/sensors/core', '/commands/servo/position', '/commands/motor/speed',
    '/perception/lane_center', '/planning/drive_mode', '/drive', '/joy',
    '/perception/lane_obstacle_m', '/perception/path_blocked_m', '/perception/lane_center_avoid',   # creative만 나온다
]


def share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def launch(path, **args):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())


def launch_setup(context):
    arg = {name: LaunchConfiguration(name).perform(context)
           for name in ('gap_speed', 'gap_max_speed', 'gap_min_speed', 'camera', 'camera_model', 'camera_driver', 'record', 'joy_config', 'direction', 'lane_straight_speed', 'gap_max_decel', 'lane_slow_s', 'lane_obstacle')}
    vesc = share('f1_bringup', 'config', 'vesc.yaml')
    # joy_config는 bringup도 쓰는 이름이라 비워 두면 그 빈 값이 bringup에 넘어가 조이스틱이 설정 없이 뜬다
    # (RB 잠금이 안 풀려 차가 안 간다, 2026-11-29). 비었으면 bringup 기본 파일을 직접 준다.
    stack = {'vesc_config': vesc, 'sensors_config': share('f1_bringup', 'config', 'lidar.yaml'),
             'joy_config': arg['joy_config'] or share('f1tenth_stack', 'config', 'joy_teleop.yaml')}

    actions = [
        # 차량: 조이스틱, mux, VESC, vesc_to_odom(TF 끔), LiDAR, base_link→laser TF (= f110)
        launch(share('f1tenth_stack', 'launch', 'bringup_launch.py'), **stack),
        # 바퀴 odom (/odom_corrected): 차선 추종 지연 보정이 쓴다
        Node(package='f1_localization', executable='vesc_odom_node', parameters=[vesc], output='screen'),
        # 주행: gap follow + 판단 (+ 카메라 인지·차선 추종)
        launch(share('f1_bringup', 'launch', 'race.launch.py'),
               mode='car', camera=arg['camera'], camera_model=arg['camera_model'], direction=arg['direction'], gap_speed=arg['gap_speed'], gap_max_speed=arg['gap_max_speed'], gap_min_speed=arg['gap_min_speed'],
               lane_straight_speed=arg['lane_straight_speed'], gap_max_decel=arg['gap_max_decel'],
               lane_slow_s=arg['lane_slow_s'], lane_obstacle=arg['lane_obstacle']),
    ]
    if arg['camera'] == 'true' and arg['camera_driver'] == 'true':
        actions.append(launch(share('spinnaker_camera_driver', 'launch', 'driver_node.launch.py'),
                              camera_type='blackfly_s', serial=CAMERA_SERIAL))
    if arg['record']:
        out = os.path.expanduser(time.strftime('~/bags/lane_%m%d_%H%M%S_') + arg['record'])
        actions.append(ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', out, '--max-bag-duration', '60',
                 '--qos-profile-overrides-path', share('f1_bringup', 'config', 'recording_qos.yaml'), *RECORD_TOPICS],
            output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        # 1920x1200 영상이 노드 사이에서 빠지지 않게 (README 4장). 이 launch가 띄우는 모든 프로세스에 적용된다
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', share('f1_bringup', 'config', 'fastdds_large_images.xml')),
        DeclareLaunchArgument('gap_speed', default_value='', description='gap follow 고정 속도 [m/s] (주면 gap_max_speed 무시)'),
        DeclareLaunchArgument('gap_max_speed', default_value='', description='gap follow 직선 최고 속도 [m/s], 실차 기본 1.5, 조향할수록 gap_min_speed까지 감속'),
        DeclareLaunchArgument('gap_min_speed', default_value='', description='gap follow 최저 속도 [m/s] (실차 기본 0.7)'),
        DeclareLaunchArgument('lane_straight_speed', default_value='',
                              description='카메라 구간 직선 속도 [m/s]. 비우면 끔 (커브와 같은 1.0)'),
        DeclareLaunchArgument('gap_max_decel', default_value='', description='gap follow 감속 가정 [m/s^2]. 비우면 코드 기본 3.5'),
        DeclareLaunchArgument('lane_slow_s', default_value='', description='카메라 구간 앞 감속을 거는 테이프 보임 시간 [s]. 비우면 yaml 0.3'),
        DeclareLaunchArgument('lane_obstacle', default_value='', description='creative: 카메라 차선 안 장애물 정지 거리 [m]. 비우면 끔'),
        DeclareLaunchArgument('camera', default_value='true', description='true | false'),
        DeclareLaunchArgument('camera_model', default_value='auto', choices=['auto', 'hsv', 'mlp'],
                              description='테이프 찾기: auto(실차 = mlp) | hsv | mlp'),
        DeclareLaunchArgument('camera_driver', default_value='true', description='false면 카메라 드라이버를 띄우지 않는다'),
        DeclareLaunchArgument('direction', default_value='ccw', choices=['cw', 'ccw'], description='트랙 방향 (car-CCW.launch.py가 정한다)'),
        DeclareLaunchArgument('record', default_value='', description='장면 이름을 주면 ~/bags에 녹화'),
        DeclareLaunchArgument('joy_config', default_value='', description='조이스틱 설정 yaml (비우면 f1tenth_stack 기본)'),
        OpaqueFunction(function=launch_setup),
    ])
