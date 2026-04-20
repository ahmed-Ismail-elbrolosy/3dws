"""DEPRECATED: Foxglove is no longer part of full_stack.launch.py.
Kept for manual use (`ros2 launch rov_stereo_bringup foxglove.launch.py`).
Primary GUI is now RViz — see full_stack.launch.py `enable_rviz` arg."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')
    address = LaunchConfiguration('address')

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='8765'),
        DeclareLaunchArgument('address', default_value='0.0.0.0'),
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{
                'port': port,
                'address': address,
                'send_buffer_limit': 10000000,
            }],
            output='screen',
        ),
    ])
