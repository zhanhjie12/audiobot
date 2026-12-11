"""Start the existing managed Agent, STL-19P and complete TF tree."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def agent_start_finished(event, context):
    if event.returncode != 0:
        return [EmitEvent(event=Shutdown(reason='micro-ROS Agent systemd service failed to start'))]
    return []


def generate_launch_description():
    # systemctl start is idempotent: reuse the already-running Agent. Its
    # service owns serial access and process restarts, including after Ctrl+C.
    agent = ExecuteProcess(cmd=['systemctl', '--user', 'start', 'microros-agent.service'],
                           name='start_managed_agent', output='screen')
    defaults = {
        'port': '/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0',
        'laser_x': '0.01', 'laser_y': '0.0', 'laser_z': '0.15',
        # Fixed mount measured 2026-10-13; user verified scan zero along vehicle front.
        'laser_roll': '0.0', 'laser_pitch': '0.0', 'laser_yaw': '0.0',
    }
    lidar_launch = Path(get_package_share_directory('ldlidar_stl_ros2')) / 'launch' / 'stl19p.launch.py'
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
        RegisterEventHandler(OnProcessExit(target_action=agent, on_exit=agent_start_finished)),
        agent,
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(lidar_launch)),
            launch_arguments={key: LaunchConfiguration(key) for key in defaults}.items()),
        Node(package='robot_bringup', executable='odom_to_tf', output='screen'),
    ])
