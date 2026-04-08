from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device_path', default_value='/dev/video1'),
        DeclareLaunchArgument('camera_info_url_left', default_value=''),
        DeclareLaunchArgument('camera_info_url_right', default_value=''),

        Node(
            package='rov_stereo_camera',
            executable='stereo_camera_node',
            name='stereo_camera',
            namespace='/rov/stereo',
            parameters=[{
                'device_path': LaunchConfiguration('device_path'),
                'frame_width': 2560,
                'frame_height': 720,
                'fps': 30.0,
                'camera_info_url_left': LaunchConfiguration('camera_info_url_left'),
                'camera_info_url_right': LaunchConfiguration('camera_info_url_right'),
            }],
            output='screen',
        ),
    ])
