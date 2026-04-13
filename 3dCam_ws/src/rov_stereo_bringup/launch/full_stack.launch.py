"""Top-level launch: brings up camera + SGM + IMU + RTAB-Map + postproc + foxglove."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    bringup_dir = get_package_share_directory('rov_stereo_bringup')
    desc_dir = get_package_share_directory('rov_stereo_description')
    launch_dir = os.path.join(bringup_dir, 'launch')

    imu_mode = LaunchConfiguration('imu_mode')
    device_path = LaunchConfiguration('device_path')
    enable_foxglove = LaunchConfiguration('enable_foxglove')
    enable_slam = LaunchConfiguration('enable_slam')

    xacro_file = os.path.join(desc_dir, 'urdf', 'rov_stereo.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    def inc(name, **kwargs):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments=list(kwargs.items()),
        )

    return LaunchDescription([
        DeclareLaunchArgument('imu_mode', default_value='zed_imu',
                              description='zed_imu | simulate | disabled'),
        DeclareLaunchArgument('device_path', default_value='/dev/video0'),
        DeclareLaunchArgument('enable_foxglove', default_value='true'),
        DeclareLaunchArgument('enable_slam', default_value='true'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher',
             parameters=[{'robot_description': robot_description}],
             output='screen'),

        inc('stereo_camera.launch.py', device_path=device_path),
        inc('sgm_gpu.launch.py'),
        inc('imu.launch.py', imu_mode=imu_mode),

        GroupAction([
            inc('slam_rtabmap.launch.py', imu_mode=imu_mode),
        ], condition=IfCondition(enable_slam)),

        inc('postproc.launch.py', imu_mode=imu_mode),

        GroupAction([
            inc('foxglove.launch.py'),
        ], condition=IfCondition(enable_foxglove)),
    ])
