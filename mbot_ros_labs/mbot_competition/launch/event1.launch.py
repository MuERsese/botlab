"""Event 1 - Competition runs (SLAM + motion controller, no planner, no teleop).

    ros2 launch mbot_bringup mbot_bringup.launch.py          # separate terminal
    ros2 launch mbot_competition event1.launch.py run:=accuracy
    ros2 launch mbot_competition event1.launch.py run:=speed

run:=accuracy  slow and precise, Start -> End -> Start, map built with mbot_slam
run:=speed     fast, Start -> End -> Start
Save the map afterwards:  ros2 run nav2_map_server map_saver_cli -f event1_map
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROFILES = {
    #            v_max  w_max  a_lin  a_ang
    'accuracy': (0.25,  1.2,   0.5,   3.0),
    'speed':    (0.80,  3.0,   1.5,   8.0),
}


def setup(context):
    run = LaunchConfiguration('run').perform(context)
    controller = LaunchConfiguration('controller').perform(context)
    path = LaunchConfiguration('path').perform(context)
    v, w, a, aw = PROFILES.get(run, PROFILES['accuracy'])

    slam = Node(package='mbot_slam', executable='slam_node', name='slam_node', output='screen')
    ctrl = Node(
        package='mbot_nav', executable='controller_node', name='controller_node', output='screen',
        parameters=[{
            'use_localization': True,
            'controller': controller,
            'max_linear_speed': v,
            'max_angular_speed': w,
            'max_linear_accel': a,
            'max_angular_accel': aw,
        }])
    # give SLAM a few seconds to publish map->odom before the waypoints arrive
    waypoints = TimerAction(period=4.0, actions=[Node(
        package='mbot_nav', executable='path_publisher', name='path_publisher', output='screen',
        parameters=[{'path': path}])])
    return [slam, ctrl, waypoints]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('run', default_value='accuracy', description='accuracy | speed'),
        DeclareLaunchArgument('controller', default_value='rtr', description='rtr | pure_pursuit'),
        DeclareLaunchArgument('path', default_value='checkpoint1_round_trip',
                              description='path_publisher preset'),
        OpaqueFunction(function=setup),
    ])
