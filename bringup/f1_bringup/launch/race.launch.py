"""전체 주행: 인지 + 판단 + 제어. 위치추정과 차량(또는 시뮬)은 먼저 따로 띄운다.

    # 시뮬: f1tenth_gym_ros를 먼저 띄운다
    ros2 launch f1_bringup race.launch.py mode:=sim
    ros2 launch f1_bringup race.launch.py mode:=sim raceline_csv:=/절대/경로/traj_race_cl.csv
    ros2 launch f1_bringup race.launch.py mode:=sim camera:=true sim_floor:=/절대/경로/demo_track_floor.yaml

    # 실차: f1tenth_stack bringup과 위치추정(f1_localization localize.launch.py)을 먼저 띄운다
    ros2 launch f1_bringup race.launch.py mode:=car raceline_csv:=/절대/경로/... camera:=true

인자
    mode          sim | car (필수). 위치 토픽과 그 기준점이 달라진다
                  sim: /ego_racecar/odom (무게중심), car: /pf/pose/odom (LiDAR 위치)
    raceline_csv  레이스라인 CSV 절대 경로. 비우면 레이스라인 없이 달린다 (gap follow + 카메라)
    gap_speed     gap follow 속도를 이 값 [m/s]로 고정 (min=max). 비우면 코드 기본값 1.7~4.5. 실차 첫 주행용
    camera        true | false. 인지(lane_detection) + 차선 추종. 카메라 바닥 보정 전에는 false
    camera_mode   guard | section (판단 규칙, planning/f1_planning/config/drive_selector.yaml)
    image_topic   카메라 영상 토픽 (기본 /flir_camera/image_raw = spinnaker_camera_driver)
    sim_floor     mode:=sim camera:=true일 때 필수. 시뮬 맵과 같은 트랙의 *_floor.yaml (resources/maps/sim).
                  가상 카메라(f1_perception sim_camera_node)가 영상을 만들고, lane_detection의 바닥 보정과
                  차선 폭은 vehicle.yaml 카메라 장착값과 이 파일로 계산해 덮어쓴다
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

POSE = {'sim': ('/ego_racecar/odom', 'cog'), 'car': ('/pf/pose/odom', 'lidar')}
# 차선 추종 지연 보정용 odom (자주 오고 부드러운 것): 시뮬은 무게중심, 실차 VESC odom은 뒤축(base_link)
ODOM = {'sim': ('/ego_racecar/odom', 'cog'), 'car': ('/odom_corrected', 'rear_axle')}  # 실차: vesc_odom_node


def config(package, name):
    return os.path.join(get_package_share_directory(package), 'config', name)


def launch_setup(context):
    arg = {name: LaunchConfiguration(name).perform(context)
           for name in ('mode', 'raceline_csv', 'camera', 'camera_mode', 'image_topic', 'sim_floor', 'gap_speed')}
    if arg['mode'] not in POSE:
        raise RuntimeError(f"mode는 sim 또는 car (지금 {arg['mode']!r})")
    vehicle = config('f1_bringup', 'vehicle.yaml')
    pose_topic, pose_point = POSE[arg['mode']]

    nodes = [
        # 제어: gap follow (수업 코드). /drive 대신 판단 노드에 낸다
        Node(package='gap_follow', executable='reactive_node.py', name='reactive_node', output='screen',
             parameters=[{'max_speed': float(arg['gap_speed']), 'min_speed': float(arg['gap_speed'])}] if arg['gap_speed'] else [],
             remappings=[('/drive', '/control/gap_drive')]),
        # 판단: 셋 중 하나를 골라 /drive로
        Node(package='f1_planning', executable='drive_selector_node', name='drive_selector', output='screen',
             parameters=[config('f1_planning', 'drive_selector.yaml'), {'camera_mode': arg['camera_mode']}]),
    ]
    if arg['raceline_csv']:
        nodes.append(Node(
            package='f1_control', executable='raceline_follow_node', name='raceline_follow', output='screen',
            parameters=[vehicle, config('f1_control', 'raceline_follow.yaml'),
                        {'raceline_csv': arg['raceline_csv'], 'pose_point': pose_point}],
            remappings=[('/pf/pose/odom', pose_topic)]))
    if arg['camera'] == 'true':
        detection = [config('f1_perception', 'lane_detection.yaml')]
        if arg['mode'] == 'sim':
            # 시뮬에는 카메라가 없다: 가상 카메라가 바닥 그림으로 영상을 만든다
            if not arg['sim_floor']:
                raise RuntimeError('mode:=sim camera:=true에는 sim_floor:=<..._floor.yaml>이 필요하다')
            from f1_perception.sim_camera_node import lane_detection_overrides
            detection.append(lane_detection_overrides(vehicle, config('f1_perception', 'camera_info.yaml'),
                                                      arg['sim_floor']))
            nodes.append(Node(package='f1_perception', executable='sim_camera_node', name='sim_camera',
                              output='screen',
                              parameters=[vehicle, config('f1_perception', 'sim_camera.yaml'),
                                          {'floor_yaml': arg['sim_floor']}],
                              remappings=[('/flir_camera/image_raw', arg['image_topic'])]))
        nodes += [
            Node(package='f1_perception', executable='lane_detection_node', name='lane_detection', output='screen',
                 parameters=detection,
                 remappings=[('/flir_camera/image_raw', arg['image_topic'])]),
            Node(package='f1_control', executable='lane_follow_node', name='lane_follow', output='screen',
                 parameters=[vehicle, config('f1_control', 'lane_follow.yaml'), {'odom_point': ODOM[arg['mode']][1]}],
                 remappings=[('/odom', ODOM[arg['mode']][0])]),
        ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', description='sim | car'),
        DeclareLaunchArgument('raceline_csv', default_value=''),
        DeclareLaunchArgument('camera', default_value='false'),
        DeclareLaunchArgument('camera_mode', default_value='guard'),
        DeclareLaunchArgument('image_topic', default_value='/flir_camera/image_raw'),
        DeclareLaunchArgument('sim_floor', default_value=''),
        DeclareLaunchArgument('gap_speed', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
