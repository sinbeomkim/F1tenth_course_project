"""Creative: 카메라 구간만 주행 + 차선 안 장애물 비켜 가기 (f1_perception lane_obstacle_node). 랩 1~3에는 없다.
늘 차선 추종만 쓴다 (drive_selector camera_only): gap follow로 넘어가지 않고, 차선을 놓치면 선다.

    ros2 launch f1_bringup car-creative.launch.py record:=creative
    ros2 run rqt_image_view rqt_image_view /perception/obstacle_image     # 확인 영상 (빨강 = 차선 안 장애물)

카메라 구간에서 카메라가 찾은 차선 안(폭 1.1 m)에 LiDAR 점이 2 m 안으로 들어오면 0.7 m/s로 줄이고, 차선 안에서
빈 공간이 넓은 쪽 한가운데로 중앙선을 옮겨 따라간다. 장애물이 차 뒤로 빠지면 원래 중앙선으로 돌아온다.
옮긴 경로에도 차가 지나갈 폭(빈 폭 0.40 m)이 없으면 LiDAR 앞 0.6 m에서 0.3 s 확인 뒤 선다 (치우면 다시 간다).
차선 밖 상자는 무시한다. 카메라 구간 속도는 1.0 (lane_straight_speed를 안 줘서 직선도 1.0).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    car = os.path.join(get_package_share_directory('f1_bringup'), 'launch', 'car.launch.py')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(car), launch_arguments={
        'direction': 'ccw', 'gap_max_speed': '2.5', 'gap_min_speed': '1.0', 'lane_obstacle': '0.6'}.items())])
