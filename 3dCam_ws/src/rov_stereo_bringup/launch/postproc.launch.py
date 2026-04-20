"""Launch post-processing nodes: cloud filter, mesh export, web viewer, status."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    imu_mode = LaunchConfiguration('imu_mode')
    device_path = LaunchConfiguration('device_path')
    depth_enhance = LaunchConfiguration('depth_enhance')
    depth_params_file = LaunchConfiguration('depth_params_file')
    sgbm_depth_enable = LaunchConfiguration('sgbm_depth_enable')
    sgbm_depth_params_file = LaunchConfiguration('sgbm_depth_params_file')
    use_gstream_capture = LaunchConfiguration('use_gstream_capture')
    left_calibration_file = LaunchConfiguration('left_calibration_file')
    right_calibration_file = LaunchConfiguration('right_calibration_file')
    pipeline_override = LaunchConfiguration('pipeline_override')

    return LaunchDescription([
        DeclareLaunchArgument('imu_mode', default_value='disabled'),
        DeclareLaunchArgument('device_path', default_value='/dev/video0'),
        DeclareLaunchArgument('depth_enhance', default_value='true'),
        DeclareLaunchArgument(
            'depth_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('rov_stereo_bringup'),
                'config',
                'depth_enhancer_params.yaml',
            ]),
        ),
        DeclareLaunchArgument('sgbm_depth_enable', default_value='false'),
        DeclareLaunchArgument(
            'sgbm_depth_params_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('rov_stereo_bringup'),
                'config',
                'sgbm_depth_params.yaml',
            ]),
        ),
        DeclareLaunchArgument('use_gstream_capture', default_value='false'),
        DeclareLaunchArgument(
            'left_calibration_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('rov_stereo_camera'),
                'config',
                'calibration',
                'left_hd720.yaml',
            ]),
        ),
        DeclareLaunchArgument(
            'right_calibration_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('rov_stereo_camera'),
                'config',
                'calibration',
                'right_hd720.yaml',
            ]),
        ),
        DeclareLaunchArgument('pipeline_override', default_value=''),

        Node(package='rov_stereo_postproc', executable='cloud_filter_node',
             name='cloud_filter', output='screen'),
        Node(package='rov_stereo_postproc', executable='mesh_export_node.py',
             name='mesh_export', output='screen'),
        Node(package='rov_stereo_postproc', executable='web_viewer_node.py',
             name='web_viewer', output='screen'),
        Node(
            package='rov_stereo_postproc',
            executable='lingbot_depth_node.py',
            name='lingbot_depth',
            parameters=[depth_params_file],
            condition=IfCondition(depth_enhance),
            output='screen',
        ),
        Node(
            package='rov_stereo_postproc',
            executable='sgbm_depth_node.py',
            name='sgbm_depth',
            parameters=[
                sgbm_depth_params_file,
                {
                    'use_gstream_capture': use_gstream_capture,
                    'device_path': device_path,
                    'left_calibration_file': left_calibration_file,
                    'right_calibration_file': right_calibration_file,
                    'pipeline_override': pipeline_override,
                },
            ],
            condition=IfCondition(sgbm_depth_enable),
            output='screen',
        ),
        Node(package='rov_stereo_postproc', executable='system_status_node.py',
             name='system_status',
             parameters=[{'imu_mode': imu_mode}],
             output='screen'),
    ])
