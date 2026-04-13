import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('rov_stereo_bringup')

    rviz_config = os.path.join(bringup_dir, 'config', 'rviz', 'stereo_pipeline.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('imu_mode', default_value='zed_imu'),
        DeclareLaunchArgument('device_path', default_value='/dev/video0'),

        # Include the full pipeline
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_dir, 'launch', 'full_stack.launch.py')
            ),
            launch_arguments={
                'imu_mode': LaunchConfiguration('imu_mode'),
                'device_path': LaunchConfiguration('device_path'),
            }.items(),
        ),

        # RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
