"""Launch the stereo camera node only."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('rov_stereo_bringup')
    params_yaml = os.path.join(bringup_dir, 'config', 'stereo_camera_params.yaml')

    device_path = LaunchConfiguration('device_path')

    return LaunchDescription([
        DeclareLaunchArgument('device_path', default_value='/dev/video0'),
        Node(
            package='rov_stereo_camera',
            executable='stereo_camera_node',
            name='stereo_camera',
            parameters=[params_yaml, {'device_path': device_path}],
            output='screen',
        ),
    ])
