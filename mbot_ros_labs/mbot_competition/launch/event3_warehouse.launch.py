"""Event 3 - warehouse crate stacking on a pre-built map.

    # 1) map the arena with tags (no deduction for slam_toolbox in Event 3):
    ros2 launch mbot_navigation slam_toolbox_online_async_launch.py
    ros2 launch mbot_vision apriltag.launch.py
    ros2 run mbot_competition tag_mapper
    ros2 run teleop_twist_keyboard teleop_twist_keyboard
    ros2 run nav2_map_server map_saver_cli -f ~/mbot_ros_labs/src/mbot_nav/maps/event3
    # 2) run the mission from the red start area:
    ros2 launch mbot_competition event3_warehouse.launch.py map_name:=event3
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    explicit = LaunchConfiguration('map_yaml').perform(context)
    name = LaunchConfiguration('map_name').perform(context)
    map_yaml = os.path.expanduser(explicit) if explicit else os.path.join(
        get_package_share_directory('mbot_nav'), 'maps', name + '.yaml')
    config = os.path.join(get_package_share_directory('mbot_competition'), 'config', 'competition.yaml')
    dry = LaunchConfiguration('fork_dry_run').perform(context) == 'true'

    return [
        Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
             parameters=[{'yaml_filename': map_yaml, 'use_sim_time': False}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_map_server', output='screen',
             parameters=[{'autostart': True}, {'node_names': ['map_server']}]),
        Node(package='mbot_slam', executable='localization_node', name='localization_node',
             output='screen', parameters=[{'publish_tf': True}]),
        # crates are obstacles in the map: a slightly smaller safety radius lets the
        # planner reach the pre-grasp poses in front of them
        Node(package='mbot_nav', executable='navigation_node', name='navigation_node', output='screen',
             parameters=[{'pose_source': 'tf', 'robot_radius': 0.11, 'goal_search_radius': 0.25}]),
        Node(package='mbot_nav', executable='controller_node', name='controller_node', output='screen',
             parameters=[{'use_localization': True, 'max_linear_speed': 0.25, 'max_angular_speed': 1.2}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('mbot_vision'), 'launch', 'apriltag.launch.py'))),
        Node(package='mbot_competition', executable='forklift_node', name='forklift_node',
             output='screen', parameters=[config, {'dry_run': dry}]),
        TimerAction(period=5.0, actions=[Node(
            package='mbot_competition', executable='warehouse_node', name='warehouse_node',
            output='screen', parameters=[config])]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='event3'),
        DeclareLaunchArgument('map_yaml', default_value=''),
        DeclareLaunchArgument('fork_dry_run', default_value='false'),
        OpaqueFunction(function=setup),
    ])
