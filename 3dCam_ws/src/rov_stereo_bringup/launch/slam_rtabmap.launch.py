"""Launch RTAB-Map stereo odometry + SLAM. Selects IMU overlay based on `imu_mode`."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('rov_stereo_bringup')

    imu_mode = LaunchConfiguration('imu_mode')

    base_yaml = os.path.join(bringup_dir, 'config', 'rtabmap_base.yaml')
    imu_overlay = PythonExpression([
        "'", os.path.join(bringup_dir, 'config', 'rtabmap_imu_on.yaml'),
        "' if '", imu_mode, "' in ('zed_imu','simulate') else '",
        os.path.join(bringup_dir, 'config', 'rtabmap_imu_off.yaml'), "'",
    ])

    stereo_remaps = [
        ('left/image_rect', '/rov/stereo/left/image_rect'),
        ('right/image_rect', '/rov/stereo/right/image_rect'),
        ('left/camera_info', '/rov/stereo/left/camera_info_rect'),
        ('right/camera_info', '/rov/stereo/right/camera_info_rect'),
        ('imu', '/rov/stereo/imu/data'),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('imu_mode', default_value='zed_imu'),

        Node(
            package='rtabmap_odom',
            executable='stereo_odometry',
            name='stereo_odometry',
            parameters=[base_yaml, imu_overlay],
            remappings=stereo_remaps + [
                ('odom', '/rov/stereo/rtabmap/odom'),
            ],
            output='screen',
        ),
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            arguments=['--delete_db_on_start'],
            parameters=[base_yaml, imu_overlay],
            remappings=stereo_remaps + [
                ('odom', '/rov/stereo/rtabmap/odom'),
                ('cloud_map', '/rov/stereo/rtabmap/cloud_map'),
                ('grid_map', '/rov/stereo/rtabmap/grid_map'),
                ('mapData', '/rov/stereo/rtabmap/mapData'),
                ('mapPath', '/rov/stereo/rtabmap/map_path'),
            ],
            output='screen',
        ),
    ])
