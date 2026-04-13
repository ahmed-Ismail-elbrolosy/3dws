"""Launch IMU driver + Madgwick filter. Select mode via `imu_mode` argument."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('rov_stereo_bringup')
    default_params = os.path.join(bringup_dir, 'config', 'imu_params.yaml')

    imu_mode = LaunchConfiguration('imu_mode')
    params_file = LaunchConfiguration('params_file')

    madgwick_remaps = [
        ('imu/data_raw', '/rov/stereo/imu/data_raw'),
        ('imu/data', '/rov/stereo/imu/data'),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('imu_mode', default_value='zed_imu',
                              description='zed_imu | simulate | disabled'),
        DeclareLaunchArgument('params_file', default_value=default_params),

        # Real ZED IMU (vendor USB)
        GroupAction(
            condition=IfCondition(PythonExpression(["'", imu_mode, "' == 'zed_imu'"])),
            actions=[
                Node(
                    package='rov_stereo_imu_usb',
                    executable='imu_usb_node',
                    name='imu_usb',
                    parameters=[params_file, {'simulate': False}],
                    output='screen',
                ),
                Node(
                    package='imu_filter_madgwick',
                    executable='imu_filter_madgwick_node',
                    name='imu_filter',
                    parameters=[params_file],
                    remappings=madgwick_remaps,
                    output='screen',
                ),
            ],
        ),

        # Synthetic gravity (bench test without hardware)
        GroupAction(
            condition=IfCondition(PythonExpression(["'", imu_mode, "' == 'simulate'"])),
            actions=[
                Node(
                    package='rov_stereo_imu_usb',
                    executable='imu_usb_node',
                    name='imu_usb',
                    parameters=[params_file, {'simulate': True}],
                    output='screen',
                ),
                Node(
                    package='imu_filter_madgwick',
                    executable='imu_filter_madgwick_node',
                    name='imu_filter',
                    parameters=[params_file],
                    remappings=madgwick_remaps,
                    output='screen',
                ),
            ],
        ),
    ])
