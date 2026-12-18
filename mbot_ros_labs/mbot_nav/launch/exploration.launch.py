from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    slam_node = Node(
        package='mbot_slam',
        executable='slam_node',
        name='slam_node',
        output='screen'
    )

    navigation_node = Node(
        package='mbot_nav',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[{'pose_source': 'tf', 'planner': LaunchConfiguration('planner')}]
    )

    controller_node = Node(
        package='mbot_nav',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_localization': True, 'controller': LaunchConfiguration('controller')}]
    )

    exploration_node = Node(
        package='mbot_nav',
        executable='exploration_node',
        name='exploration_node',
        output='screen'
    )

    planner_arg = DeclareLaunchArgument('planner', default_value='astar', description='astar | theta_star')
    controller_arg = DeclareLaunchArgument('controller', default_value='rtr', description='rtr | pure_pursuit')

    return LaunchDescription([
        planner_arg,
        controller_arg,
        slam_node,
        navigation_node,
        controller_node,
        exploration_node,
    ])
