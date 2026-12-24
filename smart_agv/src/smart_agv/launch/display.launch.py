import fcntl
from pathlib import Path
import subprocess

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from smart_agv.robot_model import build_model


def start_sensors(context):
    actions = []

    def start_if_free(label, port, node):
        if not Path(port).is_char_device():
            return LogInfo(msg=f'{label} skipped. Device missing at {port}')
        # A second serial reader can steal replies from the running driver.
        result = subprocess.run(['fuser', '-s', str(Path(port).resolve())], check=False)
        if result.returncode == 0:
            return LogInfo(msg=f'{label} port already in use. Leaving existing process running ({port}).')
        if result.returncode != 1:
            return LogInfo(msg=f'{label} skipped. Cannot check port ownership at {port}')
        return node

    if IfCondition(LaunchConfiguration('imu')).evaluate(context):
        config = Path(get_package_share_directory('yesense_std_ros2')) / 'config/yesense_config.yaml'
        port = yaml.safe_load(config.read_text())['yesense_pub']['ros__parameters']['serial_port']
        actions.append(start_if_free('IMU', port, Node(
            package='yesense_std_ros2', executable='yesense_node_publisher',
            name='yesense_pub', parameters=[str(config)], output='screen')))

    if IfCondition(LaunchConfiguration('lidar')).evaluate(context):
        port = LaunchConfiguration('lidar_port').perform(context)
        actions.append(start_if_free('LiDAR', port, Node(
            package='sllidar_ros2', executable='sllidar_node', output='screen',
            parameters=[{'serial_port': port, 'serial_baudrate': 1000000,
                         'frame_id': 'laser', 'angle_compensate': True}])))
    return actions


def start_display(context, display_nodes):
    # Keep one lock across ROS domains because they share the same serial devices.
    folder = Path.home() / '.ros'
    folder.mkdir(exist_ok=True)
    lock = (folder / 'smart_agv_display.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        return [LogInfo(msg='Smart AGV display is already running. '
                            'Use the existing window or stop its launch with Ctrl+C.')]

    # Retain the descriptor until the launch process exits, including shutdown.
    # The kernel releases the lock even on a crash. Never unlink the lock file.
    context.extend_globals({'smart_agv_display_lock': lock})
    return start_sensors(context) + display_nodes


def generate_launch_description():
    share = Path(get_package_share_directory('smart_agv'))
    dimensions = share / 'config/robot_dimensions.yaml'
    model = build_model(dimensions)
    model_yaw = yaml.safe_load(dimensions.read_text())['lidar']['yaw_deg']
    display_nodes = [
        Node(package='smart_agv_lidar', executable='lidar_filter',
             condition=IfCondition(LaunchConfiguration('filter_scan')),
             parameters=[{'center_angle': float(-model_yaw % 360), 'scan_width': 180.0}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(model, value_type=str)}]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz')),
             on_exit=[Shutdown(reason='RViz closed')],
             arguments=['-d', str(share / 'rviz/smart_agv.rviz')]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('filter_scan', default_value='true'),
        DeclareLaunchArgument('imu', default_value='true',
                              description='Start Yesense when no other IMU driver is running'),
        DeclareLaunchArgument('lidar', default_value='true',
                              description='Start the USB scanner if its port is available.'),
        DeclareLaunchArgument('lidar_port', default_value=(
            '/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_'
            '465efc950d77ed1192aff6fafdf7b791-if00-port0')),
        OpaqueFunction(function=start_display, args=[display_nodes]),
    ])
