"""Event 2 level 1 - autonomous exploration with mbot_slam, records AprilTag positions,
returns to the start pose and saves the map when exploration is complete.

    ros2 launch mbot_bringup mbot_bringup.launch.py          # separate terminal
    ros2 launch mbot_competition event2_level1.launch.py map_name:=event2
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    map_name = LaunchConfiguration('map_name').perform(context)
    config = os.path.join(get_package_share_directory('mbot_competition'), 'config', 'competition.yaml')
    exploration = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('mbot_nav'), 'launch', 'exploration.launch.py')))
    actions = [exploration]
    if LaunchConfiguration('apriltag').perform(context) == 'true':
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('mbot_vision'), 'launch', 'apriltag.launch.py'))))
        actions.append(Node(
            package='mbot_competition', executable='tag_mapper', name='tag_mapper', output='screen',
            parameters=[config, {'save_map_on_complete':
                                 os.path.expanduser(f'~/mbot_ros_labs/src/mbot_nav/maps/{map_name}')}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='event2'),
        DeclareLaunchArgument('apriltag', default_value='true'),
        OpaqueFunction(function=setup),
    ])
