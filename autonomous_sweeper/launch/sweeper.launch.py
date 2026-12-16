"""One-command bringup: simulation, localization and all Autonomous Sweeper nodes.

  ros2 launch autonomous_sweeper sweeper.launch.py
  ros2 launch autonomous_sweeper sweeper.launch.py start_cleaning:=true target_coverage:=95.0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('autonomous_sweeper')
    params_file = os.path.join(pkg, 'config', 'sweeper_params.yaml')

    args = [
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('perimeter_pass', default_value='true',
                              description='Clean along the walls before the zigzag'),
        DeclareLaunchArgument('start_cleaning', default_value='false',
                              description='Send the Clean goal automatically after start-up'),
        DeclareLaunchArgument('target_coverage', default_value='95.0',
                              description='Coverage target (%) for the automatic goal'),
    ]

    # Gazebo + robot + bridge + RViz + AMCL
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'rviz': LaunchConfiguration('rviz')}.items())

    def sweeper_node(name, extra_params=None):
        return Node(package='autonomous_sweeper', executable=name, name=name,
                    parameters=[params_file] + ([extra_params] if extra_params else []),
                    output='screen')

    nodes = [
        sweeper_node('sensor_processor'),
        sweeper_node('coverage_planner', {
            # launch arguments are strings: convert to the bool the node declares
            'perimeter_pass': ParameterValue(LaunchConfiguration('perimeter_pass'),
                                             value_type=bool)}),
        sweeper_node('motion_controller'),
        sweeper_node('cleaning_manager'),
    ]

    # Optional: send the same Clean goal you would type by hand, once everything is up
    auto_goal = TimerAction(
        period=20.0,
        condition=IfCondition(LaunchConfiguration('start_cleaning')),
        actions=[ExecuteProcess(
            cmd=['ros2', 'action', 'send_goal', '/clean',
                 'autonomous_sweeper_interfaces/action/Clean',
                 ['{target_coverage: ', LaunchConfiguration('target_coverage'), '}']],
            output='screen')])

    return LaunchDescription(args + [sim] + nodes + [auto_goal])