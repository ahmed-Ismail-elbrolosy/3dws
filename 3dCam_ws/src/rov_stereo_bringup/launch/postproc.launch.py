"""Launch post-processing nodes: cloud filter, mesh export, web viewer, status."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    imu_mode = LaunchConfiguration('imu_mode')

    return LaunchDescription([
        DeclareLaunchArgument('imu_mode', default_value='disabled'),

        Node(package='rov_stereo_postproc', executable='cloud_filter_node',
             name='cloud_filter', output='screen'),
        Node(package='rov_stereo_postproc', executable='mesh_export_node.py',
             name='mesh_export', output='screen'),
        Node(package='rov_stereo_postproc', executable='web_viewer_node.py',
             name='web_viewer', output='screen'),
        Node(package='rov_stereo_postproc', executable='system_status_node.py',
             name='system_status',
             parameters=[{'imu_mode': imu_mode}],
             output='screen'),
    ])
