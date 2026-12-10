"""Creative: 랩2 설정 + 카메라 차선 안 장애물 정지 (f1_perception lane_obstacle_node). 랩 1~3에는 없다.

    ros2 launch f1_bringup car-creative.launch.py record:=creative
    ros2 run rqt_image_view rqt_image_view /perception/obstacle_image     # 확인 영상 (빨강 = 차선 안 장애물)

카메라 구간에서 카메라가 찾은 차선 안에 LiDAR 점이 LiDAR 앞 1.2 m 안으로 0.3 s 이상 들어와 있으면 서고, 치우면 다시 간다.
차선 밖 상자는 무시한다. 카메라 구간 속도는 1.0 (lane_straight_speed를 안 줘서 직선도 1.0):
계산상 확인 0.3 s 동안 0.3 m + 정지거리 약 0.3 m (실측 감속 2.6 m/s², 지연 0.1 s 가정)라 상자 앞 약 0.6 m에 선다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    car = os.path.join(get_package_share_directory('f1_bringup'), 'launch', 'car.launch.py')
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(car), launch_arguments={
        'direction': 'ccw', 'gap_max_speed': '2.5', 'gap_min_speed': '1.0', 'lane_obstacle': '1.2'}.items())])
