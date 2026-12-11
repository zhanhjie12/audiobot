"""STL-19P and fixed mounting TF; user measurements, 2026-10-13."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'port', default_value='/dev/serial/by-path/platform-xhci-hcd.0-usb-0:2:1.0-port0'),
        DeclareLaunchArgument('laser_x', default_value='0.01'),
        DeclareLaunchArgument('laser_y', default_value='0.0'),
        DeclareLaunchArgument('laser_z', default_value='0.15'),
        DeclareLaunchArgument('laser_roll', default_value='0.0'),
        DeclareLaunchArgument('laser_pitch', default_value='0.0'),
        # User verified /scan zero along vehicle front after final mounting.
        DeclareLaunchArgument('laser_yaw', default_value='0.0'),
        Node(
            package='ldlidar_stl_ros2', executable='ldlidar_stl_ros2_node',
            name='STL19P', output='screen', parameters=[{
                'product_name': 'LDLiDAR_LD19', 'topic_name': 'scan',
                'frame_id': 'laser', 'port_name': LaunchConfiguration('port'),
                'port_baudrate': 230400, 'laser_scan_dir': True,
                'enable_angle_crop_func': False,
                'angle_crop_min': 135.0, 'angle_crop_max': 225.0,
            }]),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='base_link_to_laser', output='screen', arguments=[
                '--x', LaunchConfiguration('laser_x'),
                '--y', LaunchConfiguration('laser_y'),
                '--z', LaunchConfiguration('laser_z'),
                '--roll', LaunchConfiguration('laser_roll'),
                '--pitch', LaunchConfiguration('laser_pitch'),
                '--yaw', LaunchConfiguration('laser_yaw'),
                '--frame-id', 'base_link', '--child-frame-id', 'laser',
            ]),
    ])
