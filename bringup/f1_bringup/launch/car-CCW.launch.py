"""반시계 방향 실차 주행. 카메라 구간 설정만 다르고 나머지와 인자는 car.launch.py와 같다.

    ros2 launch f1_bringup car-CCW.launch.py record:=이름
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    car = os.path.join(get_package_share_directory('f1_bringup'), 'launch', 'car.launch.py')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(car),
                                                       launch_arguments={'direction': 'ccw'}.items())])
