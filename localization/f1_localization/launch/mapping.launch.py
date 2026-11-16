"""맵 만들기: SLAM + (선택) 카메라 테이프 그리기. 차를 저속으로 한 바퀴 돌린다.

    # 1단계: 라이다 SLAM만 → 다 돌면 맵 저장
    ros2 launch f1_localization mapping.launch.py
    ros2 run nav2_map_server map_saver_cli -f ~/wall_follow/src/f1tenth_wall_gap_follow/resources/maps/track

    # 2단계: 저장한 맵 위에 테이프 그리기. 위치추정(localize.launch.py)과 인지(lane_detection_node)가
    #        돌고 있어야 한다 (/pf/pose/odom, /perception/lane_center)
    ros2 launch f1_localization mapping.launch.py tape_map:=/절대/경로/resources/maps/track.yaml

순서와 주의는 docs/raceline.md.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('f1_localization')
    slam_defaults = os.path.join(get_package_share_directory('slam_toolbox'), 'config',
                                 'mapper_params_online_async.yaml')
    perception = os.path.join(get_package_share_directory('f1_perception'), 'config', 'lane_detection.yaml')
    vehicle = os.path.join(get_package_share_directory('f1_bringup'), 'config', 'vehicle.yaml')
    tape_map = LaunchConfiguration('tape_map')
    drawing = PythonExpression(["'", tape_map, "' != ''"])
    return LaunchDescription([
        DeclareLaunchArgument('tape_map', default_value='',
                              description='비우면 SLAM, 맵 yaml 경로를 주면 그 맵 위에 테이프를 그린다'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen', condition=UnlessCondition(drawing),
             parameters=[slam_defaults, os.path.join(share, 'config', 'slam_toolbox.yaml'),
                         {'use_sim_time': LaunchConfiguration('use_sim_time')}]),
        Node(package='f1_localization', executable='tape_mapping_node', name='tape_mapping',
             output='screen', condition=IfCondition(drawing),
             parameters=[vehicle, perception, os.path.join(share, 'config', 'tape_mapping.yaml'),
                         {'map_yaml_path': tape_map, 'use_sim_time': LaunchConfiguration('use_sim_time')}]),
    ])
