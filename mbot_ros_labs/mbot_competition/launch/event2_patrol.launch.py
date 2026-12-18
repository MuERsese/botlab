"""Event 2 levels 2 and 3 - worksite patrol on the saved map.

    # after level 1 (map + tags.yaml saved), rebuild mbot_nav so the map is installed
    ros2 launch mbot_bringup mbot_bringup.launch.py          # separate terminal
    ros2 launch mbot_competition event2_patrol.launch.py map_name:=event2 level:=2
    ros2 launch mbot_competition event2_patrol.launch.py map_name:=event2 level:=3
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nav_stack(map_yaml, reinvigorate=False):
    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': map_yaml, 'use_sim_time': False}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map_server', output='screen',
             parameters=[{'autostart': True}, {'node_names': ['map_server']}]),
        Node(package='mbot_slam', executable='localization_node', name='localization_node',
             output='screen', parameters=[{'publish_tf': True, 'reinvigorate': reinvigorate}]),
        Node(package='mbot_nav', executable='navigation_node', name='navigation_node', output='screen',
             parameters=[{'pose_source': 'tf'}]),
        Node(package='mbot_nav', executable='controller_node', name='controller_node', output='screen',
             parameters=[{'use_localization': True, 'max_linear_speed': 0.3, 'max_angular_speed': 1.5}]),
    ]


def map_path(context):
    explicit = LaunchConfiguration('map_yaml').perform(context)
    if explicit:
        return os.path.expanduser(explicit)
    name = LaunchConfiguration('map_name').perform(context)
    return os.path.join(get_package_share_directory('mbot_nav'), 'maps', name + '.yaml')


def setup(context):
    level = int(LaunchConfiguration('level').perform(context))
    config = os.path.join(get_package_share_directory('mbot_competition'), 'config', 'competition.yaml')
    actions = nav_stack(map_path(context), reinvigorate=(level >= 3))
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
        os.path.join(get_package_share_directory('mbot_vision'), 'launch', 'apriltag.launch.py'))))
    actions.append(TimerAction(period=5.0, actions=[Node(
        package='mbot_competition', executable='patrol_node', name='patrol_node', output='screen',
        parameters=[config, {'level': level}])]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='event2'),
        DeclareLaunchArgument('map_yaml', default_value='', description='full path, overrides map_name'),
        DeclareLaunchArgument('level', default_value='2', description='2 | 3'),
        OpaqueFunction(function=setup),
    ])
