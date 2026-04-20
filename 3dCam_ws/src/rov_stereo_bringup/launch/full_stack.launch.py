"""Top-level launch: stereo pipeline + IMU + RTAB-Map + postproc + RViz."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    bringup_dir = get_package_share_directory('rov_stereo_bringup')
    desc_dir = get_package_share_directory('rov_stereo_description')
    launch_dir = os.path.join(bringup_dir, 'launch')
    rviz_config = os.path.join(bringup_dir, 'config', 'rviz', 'stereo_pipeline.rviz')

    imu_mode = LaunchConfiguration('imu_mode')
    device_path = LaunchConfiguration('device_path')
    enable_rviz = LaunchConfiguration('enable_rviz')
    enable_slam = LaunchConfiguration('enable_slam')
    depth_enhance = LaunchConfiguration('depth_enhance')
    sgbm_depth_enable = LaunchConfiguration('sgbm_depth_enable')
    use_gstream_capture = LaunchConfiguration('use_gstream_capture')
    left_calibration_file = LaunchConfiguration('left_calibration_file')
    right_calibration_file = LaunchConfiguration('right_calibration_file')
    pipeline_override = LaunchConfiguration('pipeline_override')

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
        DeclareLaunchArgument('enable_rviz', default_value='true'),
        DeclareLaunchArgument('enable_slam', default_value='true'),
        DeclareLaunchArgument('depth_enhance', default_value='true'),
        DeclareLaunchArgument('sgbm_depth_enable', default_value='false'),
        DeclareLaunchArgument('use_gstream_capture', default_value='false'),
        DeclareLaunchArgument(
            'left_calibration_file',
            default_value=os.path.join(
                get_package_share_directory('rov_stereo_camera'),
                'config',
                'calibration',
                'left_hd720.yaml',
            ),
        ),
        DeclareLaunchArgument(
            'right_calibration_file',
            default_value=os.path.join(
                get_package_share_directory('rov_stereo_camera'),
                'config',
                'calibration',
                'right_hd720.yaml',
            ),
        ),
        DeclareLaunchArgument('pipeline_override', default_value=''),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher',
             parameters=[{'robot_description': robot_description}],
             output='screen'),

        GroupAction([
            inc('stereo_camera.launch.py', device_path=device_path),
            inc('sgm_gpu.launch.py'),
        ], condition=IfCondition(PythonExpression(["'", sgbm_depth_enable, "' != 'true'"]))),

        GroupAction([
            inc('stereo_camera.launch.py', device_path=device_path),
        ], condition=IfCondition(PythonExpression(["'", sgbm_depth_enable, "' == 'true' and '", use_gstream_capture, "' != 'true'"]))),

        inc('imu.launch.py', imu_mode=imu_mode),

        GroupAction([
            inc('slam_rtabmap.launch.py', imu_mode=imu_mode),
        ], condition=IfCondition(enable_slam)),

        inc(
            'postproc.launch.py',
            imu_mode=imu_mode,
            device_path=device_path,
            depth_enhance=depth_enhance,
            sgbm_depth_enable=sgbm_depth_enable,
            use_gstream_capture=use_gstream_capture,
            left_calibration_file=left_calibration_file,
            right_calibration_file=right_calibration_file,
            pipeline_override=pipeline_override,
        ),

        GroupAction([
            Node(
                package='rviz2', executable='rviz2', name='rviz2',
                arguments=['-d', rviz_config],
                output='screen',
            ),
        ], condition=IfCondition(enable_rviz)),
    ])
