"""Replay real sensors through gap follow, camera perception and the course selector."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter
import yaml


def replay(context):
    share = Path(get_package_share_directory('f1_bringup'))
    bag = Path(LaunchConfiguration('bag').perform(context)).expanduser()
    inputs = ['/scan', '/flir_camera/image_raw', '/odom_corrected']
    metadata = yaml.safe_load((bag / 'metadata.yaml').read_text()) or {}
    topics = metadata.get('rosbag2_bagfile_information', {}).get('topics_with_message_count', [])
    recorded = {t['topic_metadata']['name'] for t in topics if t['message_count']}
    missing = set(inputs) - recorded
    if missing:
        raise RuntimeError(f'{bag} has no recorded messages for {sorted(missing)}')
    player = ExecuteProcess(cmd=['ros2', 'bag', 'play', str(bag), '--clock', '50',
                                 '--topics', *inputs, '--rate', LaunchConfiguration('rate'),
                                 '--read-ahead-queue-size', '12', '--delay', '4',
                                 '--disable-keyboard-controls'], output='screen')
    return [
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        SetEnvironmentVariable('ROS_DOMAIN_ID', LaunchConfiguration('domain')),
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', str(share / 'config/fastdds_large_images.xml')),
        SetParameter(name='use_sim_time', value=True),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share / 'launch/race.launch.py')),
                                 launch_arguments={'mode': 'car', 'camera': 'true', 'camera_model': 'mlp',
                                                   'drive_topic': '/replay/drive'}.items()),
        RegisterEventHandler(OnProcessExit(target_action=player, on_exit=[
            EmitEvent(event=Shutdown(reason='Bag player finished'))])),
        player,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Recorded bag directory'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('domain', default_value='87', description='Local replay ROS domain'),
        OpaqueFunction(function=replay),
    ])
