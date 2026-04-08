import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('rov_vslam')
    rviz_config_dir = os.path.join(pkg_share, 'rviz', 'vslam.rviz')
    
    # We use empty params for sbs_splitter since actual yaml parsing would be in the node
    # Usually you'd pass the yaml file as a parameter file to the node.

    return LaunchDescription([
        # 1. SBS Splitter Node
        Node(
            package='rov_vslam',
            executable='sbs_splitter_node',
            name='sbs_splitter_node',
            output='screen'
        ),
        
        # 2. RTAB-Map Stereo Odometry
        Node(
            package='rtabmap_ros', executable='stereo_odometry', output='screen',
            parameters=[{
                'frame_id': 'base_link',
                'subscribe_stereo': True,
                'odom_tf_angular_variance': 0.001,
                'odom_tf_linear_variance': 0.001,
            }],
            remappings=[
                ('left/image_rect', '/zedcam/left/image_rect'),
                ('right/image_rect', '/zedcam/right/image_rect'),
                ('left/camera_info', '/zedcam/left/camera_info'),
                ('right/camera_info', '/zedcam/right/camera_info'),
                ('odom', '/odom')
            ]
        ),

        # 3. RTAB-Map SLAM Node
        Node(
            package='rtabmap_ros', executable='rtabmap', output='screen',
            parameters=[{
                'frame_id': 'base_link',
                'subscribe_stereo': True,
                'subscribe_depth': False,
                'subscribe_rgb': False,
                'subscribe_odom_info': True,
                'database_path': '~/.ros/rtabmap.db',
                'approx_sync': True,
            }],
            remappings=[
                ('left/image_rect', '/zedcam/left/image_rect'),
                ('right/image_rect', '/zedcam/right/image_rect'),
                ('left/camera_info', '/zedcam/left/camera_info'),
                ('right/camera_info', '/zedcam/right/camera_info'),
            ],
            arguments=['-d'] # This will delete the previous database on start
        ),

        # 4. RViz
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config_dir],
            output='screen'
        )
    ])