"""위치추정: 저장한 맵 + particle filter (~/f1tenth_ws의 particle_filter 패키지).

    ros2 launch f1_localization localize.launch.py map:=/절대/경로/resources/maps/track.yaml

원래 particle_filter의 localize_launch.py는 맵 이름을 그 패키지 안 파일로 고정한다. 여기서는 맵
경로를 인자로 받고, 나머지는 particle_filter의 config/localize.yaml을 그대로 쓴다.
출력 /pf/pose/odom (LiDAR 위치 기준)을 제어의 raceline_follow가 받는다.
RViz의 2D Pose Estimate로 처음 위치를 찍어 줘야 한다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pf_config = os.path.join(get_package_share_directory('particle_filter'), 'config', 'localize.yaml')
    sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='맵 yaml 절대 경로 (위치추정에는 테이프를 그리지 않은 원본)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('odom_topic', default_value='/odom_corrected',
                              description='particle filter가 받을 바퀴 odom 토픽'),
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': LaunchConfiguration('map'), 'topic': 'map', 'frame_id': 'map',
                          'use_sim_time': sim_time}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'use_sim_time': sim_time, 'autostart': True, 'node_names': ['map_server']}]),
        Node(package='particle_filter', executable='particle_filter', name='particle_filter', output='screen',
             parameters=[pf_config, {'use_sim_time': sim_time}],
             # 실차 바퀴 odom은 vesc_odom_node가 낸다 (f1tenth_system의 /odom은 속도 부호가 반대). 시뮬은 odom_topic:=/odom
             remappings=[('/odom', LaunchConfiguration('odom_topic'))]),
    ])
