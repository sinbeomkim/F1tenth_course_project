"""전체 주행: 인지 + 판단 + 제어. 위치추정과 차량(또는 시뮬)은 먼저 따로 띄운다.

    # 시뮬: f1tenth_gym_ros를 먼저 띄운다
    ros2 launch f1_bringup race.launch.py mode:=sim
    ros2 launch f1_bringup race.launch.py mode:=sim raceline_csv:=/절대/경로/traj_race_cl.csv

    # 실차: f1tenth_stack bringup과 위치추정(f1_localization localize.launch.py)을 먼저 띄운다
    ros2 launch f1_bringup race.launch.py mode:=car raceline_csv:=/절대/경로/... camera:=true

인자
    mode          sim | car (필수). 위치 토픽과 그 기준점이 달라진다
                  sim: /ego_racecar/odom (무게중심), car: /pf/pose/odom (LiDAR 위치)
    raceline_csv  레이스라인 CSV 절대 경로. 비우면 레이스라인 없이 달린다 (gap follow + 카메라)
    camera        true | false. 인지(lane_detection) + 차선 추종. 카메라 바닥 보정 전에는 false
    camera_mode   guard | section (판단 규칙, planning/f1_planning/config/drive_selector.yaml)
    image_topic   카메라 영상 토픽 (기본 /flir_camera/image_raw = spinnaker_camera_driver)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

POSE = {'sim': ('/ego_racecar/odom', 'cog'), 'car': ('/pf/pose/odom', 'lidar')}


def config(package, name):
    return os.path.join(get_package_share_directory(package), 'config', name)


def launch_setup(context):
    arg = {name: LaunchConfiguration(name).perform(context)
           for name in ('mode', 'raceline_csv', 'camera', 'camera_mode', 'image_topic')}
    if arg['mode'] not in POSE:
        raise RuntimeError(f"mode는 sim 또는 car (지금 {arg['mode']!r})")
    vehicle = config('f1_bringup', 'vehicle.yaml')
    pose_topic, pose_point = POSE[arg['mode']]

    nodes = [
        # 제어: gap follow (수업 코드). /drive 대신 판단 노드에 낸다
        Node(package='gap_follow', executable='reactive_node.py', name='reactive_node', output='screen',
             remappings=[('/drive', '/control/gap_drive')]),
        # 판단: 셋 중 하나를 골라 /drive로
        Node(package='f1_planning', executable='drive_selector_node', name='drive_selector', output='screen',
             parameters=[config('f1_planning', 'drive_selector.yaml'), {'camera_mode': arg['camera_mode']}]),
    ]
    if arg['raceline_csv']:
        nodes.append(Node(
            package='f1_control', executable='raceline_follow_node', name='raceline_follow', output='screen',
            parameters=[vehicle, config('f1_control', 'raceline_follow.yaml'),
                        {'raceline_csv': arg['raceline_csv'], 'pose_point': pose_point}],
            remappings=[('/pf/pose/odom', pose_topic)]))
    if arg['camera'] == 'true':
        nodes += [
            Node(package='f1_perception', executable='lane_detection_node', name='lane_detection', output='screen',
                 parameters=[config('f1_perception', 'lane_detection.yaml')],
                 remappings=[('/flir_camera/image_raw', arg['image_topic'])]),
            Node(package='f1_control', executable='lane_follow_node', name='lane_follow', output='screen',
                 parameters=[vehicle, config('f1_control', 'lane_follow.yaml')]),
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', description='sim | car'),
        DeclareLaunchArgument('raceline_csv', default_value=''),
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument('camera_mode', default_value='guard'),
        DeclareLaunchArgument('image_topic', default_value='/flir_camera/image_raw'),
        OpaqueFunction(function=launch_setup),
    ])
