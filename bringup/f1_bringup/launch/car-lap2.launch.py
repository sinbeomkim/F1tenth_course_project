"""랩2: 반시계 방향(CCW) 실차 주행, gap follow 직선 최고 2.5 m/s. 나머지 설정과 인자는 car.launch.py와 같다.

    ros2 launch f1_bringup car-lap2.launch.py record:=lap2

2026-12-03 저녁 실차 설정 (커브 중앙선 수정 뒤). 랩1 = 1.5 m/s, 랩2 = 2.5 m/s. 카메라 구간 안은 둘 다 1.0 m/s.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    car = os.path.join(get_package_share_directory('f1_bringup'), 'launch', 'car.launch.py')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(car),
                                                       launch_arguments={'direction': 'ccw', 'gap_max_speed': '2.5'}.items())])
