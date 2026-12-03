"""랩2: 반시계 방향(CCW) 실차 주행. gap follow 직선 최고 2.5 m/s, 최저 1.0 m/s, 카메라 구간 직선 2.0 m/s
(커브·출구는 1.0). 나머지 설정과 인자(record 등)는 car.launch.py와 같다.
여기서 정한 속도는 고정이다. 다른 값으로 시험하려면 car-CCW.launch.py에 같은 인자를 준다.

    ros2 launch f1_bringup car-lap2.launch.py record:=lap2

2026-12-03 저녁 실차 설정 (커브 중앙선 수정 뒤). 랩1 = 1.5 m/s, 카메라 구간 1.0 m/s.
2026-12-03 23:55, 23:57 실차: 최저 1.0 + 카메라 직선 2.2로 카메라 구간 8번 모두 통과 (한 번 6.9~7.6 s, 1.0일 때 9 s).
2026-12-04 00:03 실차: 2.2에서는 출구 커브에 1.2~1.75 m/s로 들어가 바깥으로 크게 돌아 통로 입구 벽에 0.28 m까지 붙었다 → 2.0.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    car = os.path.join(get_package_share_directory('f1_bringup'), 'launch', 'car.launch.py')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(car), launch_arguments={
        'direction': 'ccw', 'gap_max_speed': '2.5', 'gap_min_speed': '1.0', 'lane_straight_speed': '2.0'}.items())])
