"""Display moving wheels in an isolated demo or with existing feedback."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from smart_agv.robot_model import build_model


def nodes(context):
    demo = LaunchConfiguration('demo').perform(context) == 'true'
    share = Path(get_package_share_directory('smart_agv'))
    path = share / 'config/robot_dimensions.yaml'
    drive = yaml.safe_load(path.read_text())['drive']
    model = build_model(path, moving=True)
    actions = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(model, value_type=str)}]),
        Node(package='smart_agv', executable='wheel_odometry',
             parameters=[{'publish_joints': True}],
             remappings=[('/wheel/velocity', '/demo/wheel_velocity')] if demo else []),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             arguments=['-d', str(share / 'rviz/wheels.rviz')]),
    ]
    if demo:
        actions.append(Node(package='smart_agv', executable='wheel_demo', parameters=[{
            'radius': drive['wheel_diameter_mm']/2000., 'track': drive['wheel_separation_mm']/1000.
        }]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('demo', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=nodes),
    ])
