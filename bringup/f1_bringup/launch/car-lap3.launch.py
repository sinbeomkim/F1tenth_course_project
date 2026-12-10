"""랩3: 반시계 방향(CCW) 실차 주행. 랩2와 같은 설정에 gap follow 직선 최고 속도만 3.0 m/s
(최저 1.0, 카메라 구간 직선 2.0, 커브·출구 1.0). 나머지 설정과 인자(record 등)는 car.launch.py와 같다.

    ros2 launch f1_bringup car-lap3.launch.py record:=lap3

2026-12-10 추가 (사용자 요청). 감속 가정 3.0, lane_slow_s 0.1을 따로 줬다가 같은 날 랩2와 똑같이 맞췄다.
랩2 값 그대로라 3.0 m/s에서는 계산상 장애물 1 m 앞에 약 2.5 m/s(랩2 2.3), 카메라 구간에 약 2.6 m/s(랩2 2.1)로 닿는다
(실측 감속 2.6 m/s², 지연 0.05 s). 휩쓸림 검사 거리는 reactive_node 상한 0.5 m (3.0 m/s x 0.20 s = 0.6 m).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    car = os.path.join(get_package_share_directory('f1_bringup'), 'launch', 'car.launch.py')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(car), launch_arguments={
        'direction': 'ccw', 'gap_max_speed': '3.0', 'gap_min_speed': '1.0', 'lane_straight_speed': '2.0'}.items())])
