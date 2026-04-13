"""Launch the CUDA SGM disparity node."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('rov_stereo_bringup')
    default_params = os.path.join(bringup_dir, 'config', 'sgm_gpu_params.yaml')
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(
            package='rov_stereo_sgm_gpu',
            executable='sgm_gpu_node',
            name='sgm_gpu',
            parameters=[params_file],
            output='screen',
        ),
    ])
