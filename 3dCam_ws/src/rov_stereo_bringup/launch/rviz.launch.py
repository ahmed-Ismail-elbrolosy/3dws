"""Standalone RViz launch — starts ONLY rviz2 with the stereo pipeline config.
Full pipeline now launches RViz by default (enable_rviz:=true in full_stack)."""
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('rov_stereo_bringup')
    rviz_config = os.path.join(bringup_dir, 'config', 'rviz', 'stereo_pipeline.rviz')

    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        ),
    ])
