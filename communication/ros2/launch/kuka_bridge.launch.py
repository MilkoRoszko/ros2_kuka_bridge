"""Starts the headless KUKA bridge node (optionally against the simulator).

    ros2 launch kuka_agilus_bridge kuka_bridge.launch.py
    ros2 launch kuka_agilus_bridge kuka_bridge.launch.py use_sim:=true
    ros2 launch kuka_agilus_bridge kuka_bridge.launch.py config:=/path/to/my.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackagePrefix, FindPackageShare

PACKAGE = 'kuka_agilus_bridge'


def generate_launch_description():
    config = LaunchConfiguration('config')
    use_sim = LaunchConfiguration('use_sim')

    default_config = PathJoinSubstitution([FindPackageShare(PACKAGE), 'config', 'kuka_bridge.yaml'])
    simulator = PathJoinSubstitution([FindPackagePrefix(PACKAGE), 'lib', PACKAGE, 'kuka_sim_robot'])

    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Bridge parameter file'),
        DeclareLaunchArgument('use_sim', default_value='false',
                              description='Start kuka_sim_robot and connect to 127.0.0.1'),

        ExecuteProcess(cmd=[simulator], output='screen', condition=IfCondition(use_sim)),

        Node(package=PACKAGE, executable='kuka_bridge_node', name='kuka_bridge', output='screen',
             parameters=[config], condition=UnlessCondition(use_sim)),
        Node(package=PACKAGE, executable='kuka_bridge_node', name='kuka_bridge', output='screen',
             parameters=[config, {'robot_ip': '127.0.0.1'}], condition=IfCondition(use_sim)),
    ])
