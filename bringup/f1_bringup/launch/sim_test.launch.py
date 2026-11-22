"""시뮬 시험 한 번에: 시뮬 + RViz, 주행(가상 카메라 포함), 기록기, 중앙선 Hz, 카메라 화면.

    humble && source ~/f1sim_C/install/setup.zsh && source ~/wall_follow/install/setup.zsh
    ros2 launch f1_bringup sim_test.launch.py
    # 끝낼 때 Ctrl+C 한 번 (기록기가 파일을 닫는다). 결과 보기:
    python3 ~/wall_follow/src/f1tenth_wall_gap_follow/resources/maps/sim/analyze_run.py <기록 csv>

인자
    sim_floor   가상 카메라 바닥 그림 yaml. 비우면 시뮬 sim.yaml의 map_path + '_floor.yaml' (시뮬 맵과 같은 트랙)
    record      기록 csv 경로. 비우면 ~/sim_runs/run_<날짜_시간>.csv, false면 기록 안 함
    view        true면 rqt_image_view로 카메라 화면 (기본 true)
    hz          true면 ros2 topic hz /perception/lane_center를 출력 (기본 true)

큰 카메라 영상이 노드 사이에서 빠지지 않게 FASTRTPS_DEFAULT_PROFILES_FILE을 이 launch가 직접 넣는다
(config/fastdds_large_images.xml, README 4장). 그래서 터미널 설정과 상관없이 같은 조건으로 돈다.
기록기·분석은 demo_track 전용이다 (resources/maps/sim).
"""

import os
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def share(package, *parts):
    return os.path.join(get_package_share_directory(package), *parts)


def launch_setup(context):
    arg = {k: LaunchConfiguration(k).perform(context) for k in ('sim_floor', 'record', 'view', 'hz')}
    floor = arg['sim_floor']
    if not floor:
        sim = yaml.safe_load(open(share('f1tenth_gym_ros', 'config', 'sim.yaml')))['bridge']['ros__parameters']
        floor = sim['map_path'] + '_floor.yaml'
    if not os.path.isfile(floor):
        raise RuntimeError(f'바닥 그림 yaml이 없다: {floor}. sim.yaml map_path가 resources/maps/sim 맵인지 보거나 sim_floor:=로 준다')

    actions = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(share('f1tenth_gym_ros', 'launch', 'gym_bridge_launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(share('f1_bringup', 'launch', 'race.launch.py')),
                                 launch_arguments={'mode': 'sim', 'camera': 'true', 'sim_floor': floor}.items()),
    ]
    if arg['record'] != 'false':
        out = arg['record'] or os.path.expanduser(time.strftime('~/sim_runs/run_%Y%m%d_%H%M%S.csv'))
        os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
        actions.append(ExecuteProcess(cmd=['python3', os.path.join(os.path.dirname(floor), 'sim_recorder.py'), out],
                                      name='sim_recorder', output='screen'))
    if arg['hz'] == 'true':
        actions.append(ExecuteProcess(cmd=['ros2', 'topic', 'hz', '/perception/lane_center'],
                                      name='lane_center_hz', output='screen'))
    if arg['view'] == 'true':
        actions.append(Node(package='rqt_image_view', executable='rqt_image_view',
                            arguments=['/flir_camera/image_raw'], output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', share('f1_bringup', 'config', 'fastdds_large_images.xml')),
        DeclareLaunchArgument('sim_floor', default_value=''),
        DeclareLaunchArgument('record', default_value=''),
        DeclareLaunchArgument('view', default_value='true'),
        DeclareLaunchArgument('hz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
