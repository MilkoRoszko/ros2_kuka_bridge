"""RViz visualisation of the KUKA KR 6 R900 sixx driven by the bridge.

    # GUI + built-in simulator + RViz (no robot needed)
    ros2 launch kuka_agilus_bridge kuka_rviz.launch.py use_sim:=true

    # GUI + real robot + RViz (press Connect in the GUI)
    ros2 launch kuka_agilus_bridge kuka_rviz.launch.py

    # headless bridge node instead of the GUI
    ros2 launch kuka_agilus_bridge kuka_rviz.launch.py mode:=node use_sim:=true

    # only the model with joint sliders (check the URDF, no bridge)
    ros2 launch kuka_agilus_bridge kuka_rviz.launch.py mode:=preview

    # only robot_state_publisher + RViz (bridge started elsewhere)
    ros2 launch kuka_agilus_bridge kuka_rviz.launch.py mode:=none

Arguments: mode (gui|node|preview|none), use_sim, rviz, config.
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PACKAGE = 'kuka_agilus_bridge'
MODES = ('gui', 'node', 'preview', 'none')


def _is_true(value):
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def _setup(context):
    share = get_package_share_directory(PACKAGE)
    mode = LaunchConfiguration('mode').perform(context)
    use_sim = _is_true(LaunchConfiguration('use_sim').perform(context))
    use_rviz = _is_true(LaunchConfiguration('rviz').perform(context))
    config = LaunchConfiguration('config').perform(context) or os.path.join(share, 'config', 'kuka_bridge.yaml')

    if mode not in MODES:
        raise RuntimeError(f"mode must be one of {MODES}, got '{mode}'")

    with open(os.path.join(share, 'config', 'urdf', 'kr6_r900_sixx.urdf'), encoding='utf-8') as f:
        robot_description = f.read()

    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description}]),
    ]
    if use_rviz:
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', os.path.join(share, 'config', 'rviz', 'kuka_bridge.rviz')]))

    if mode == 'preview':
        actions.append(Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'))

    elif mode == 'gui':
        gui_args = ['--config', config]
        if use_sim:
            gui_args.append('--sim')  # built-in simulator + auto-connect to 127.0.0.1
        actions.append(Node(package=PACKAGE, executable='kuka_gui', name='kuka_bridge', output='screen',
                            arguments=gui_args))

    elif mode == 'node':
        params = [config]
        if use_sim:
            simulator = os.path.join(get_package_prefix(PACKAGE), 'lib', PACKAGE, 'kuka_sim_robot')
            actions.append(ExecuteProcess(cmd=[simulator], output='screen'))
            params.append({'robot_ip': '127.0.0.1'})
        actions.append(Node(package=PACKAGE, executable='kuka_bridge_node', name='kuka_bridge', output='screen',
                            parameters=params))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='gui', description='gui | node | preview | none'),
        DeclareLaunchArgument('use_sim', default_value='false', description='Use the robot simulator (127.0.0.1)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('config', default_value='', description='Bridge config (default: installed config)'),
        OpaqueFunction(function=_setup),
    ])
