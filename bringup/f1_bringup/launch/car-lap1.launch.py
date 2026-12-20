"""랩1: 반시계 방향(CCW) 실차 주행. gap follow 최고 1.5 m/s, 카메라 구간 직선 2.0 m/s (커브·출구 1.0).
나머지 설정과 인자(record 등)는 car.launch.py와 같음.

    ros2 launch f1_bringup car-lap1.launch.py record:=lap1
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    car = os.path.join(get_package_share_directory('f1_bringup'), 'launch', 'car.launch.py')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(car),
                                                       launch_arguments={'direction': 'ccw', 'gap_max_speed': '1.5',
                                                                         'lane_straight_speed': '2.0'}.items())])
