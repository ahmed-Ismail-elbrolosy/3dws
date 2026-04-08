import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    bringup_dir = get_package_share_directory('rov_stereo_bringup')
    desc_dir = get_package_share_directory('rov_stereo_description')

    imu_mode = LaunchConfiguration('imu_mode')

    # URDF
    xacro_file = os.path.join(desc_dir, 'urdf', 'rov_stereo.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    # Shared RTAB-Map parameters (passed as dict to avoid YAML namespace issues)
    rtabmap_params = {
        'subscribe_stereo': True,
        'subscribe_depth': False,
        'subscribe_rgb': False,
        'frame_id': 'rov_base_link',
        'odom_frame_id': 'odom',
        'approx_sync': True,
        'sync_queue_size': 10,
        'Vis/FeatureType': '8',
        'Vis/MinInliers': '15',
        'Vis/MaxFeatures': '1000',
        'Kp/DetectorStrategy': '8',
        'RGBD/AngularUpdate': '0.1',
        'RGBD/LinearUpdate': '0.1',
        'Mem/IncrementalMemory': 'true',
        'Mem/STMSize': '30',
        'Optimizer/Strategy': '2',
        'Optimizer/Iterations': '20',
    }

    # Common stereo topic remappings (used by both odom and slam)
    stereo_remappings = [
        ('left/image_rect', '/rov/stereo/left/image_rect'),
        ('right/image_rect', '/rov/stereo/right/image_rect'),
        ('left/camera_info', '/rov/stereo/left/camera_info'),
        ('right/camera_info', '/rov/stereo/right/camera_info'),
        ('imu', '/rov/stereo/imu/data'),
    ]

    return LaunchDescription([
        # ── Arguments ────────────────────────────────────────
        DeclareLaunchArgument('imu_mode', default_value='disabled',
                              description='IMU mode: enabled or disabled'),
        DeclareLaunchArgument('device_path', default_value='/dev/video1'),

        # ── TF / URDF ───────────────────────────────────────
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
            output='screen',
        ),

        # ── Stereo Camera ───────────────────────────────────
        Node(
            package='rov_stereo_camera',
            executable='stereo_camera_node',
            name='stereo_camera',
            parameters=[{
                'device_path': LaunchConfiguration('device_path'),
                'frame_width': 2560,
                'frame_height': 720,
                'fps': 30.0,
            }],
            output='screen',
        ),

        # ── CUDA SGM Stereo ─────────────────────────────────
        Node(
            package='rov_stereo_sgm_gpu',
            executable='sgm_gpu_node',
            name='sgm_gpu',
            parameters=[{
                'num_disparities': 128,
                'block_size': 5,
                'p1': 10,
                'p2': 120,
            }],
            output='screen',
        ),

        # ── IMU (conditional) ───────────────────────────────
        GroupAction(
            condition=IfCondition(PythonExpression(["'", imu_mode, "' == 'enabled'"])),
            actions=[
                Node(
                    package='rov_stereo_imu_usb',
                    executable='imu_usb_node',
                    name='imu_usb',
                    parameters=[{
                        'simulate': True,
                        'publish_rate': 200.0,
                    }],
                    output='screen',
                ),
                Node(
                    package='imu_filter_madgwick',
                    executable='imu_filter_madgwick_node',
                    name='imu_filter',
                    parameters=[{
                        'use_mag': False,
                        'publish_tf': False,
                        'world_frame': 'enu',
                    }],
                    remappings=[
                        ('imu/data_raw', '/rov/stereo/imu/data_raw'),
                        ('imu/data', '/rov/stereo/imu/data'),
                    ],
                    output='screen',
                ),
            ],
        ),

        # ── RTAB-Map Stereo Odometry ────────────────────────
        Node(
            package='rtabmap_odom',
            executable='stereo_odometry',
            name='stereo_odometry',
            output='screen',
            parameters=[{
                'frame_id': 'rov_base_link',
                'odom_frame_id': 'odom',
                'approx_sync': True,
                'sync_queue_size': 10,
                'Vis/FeatureType': '8',
                'Vis/MinInliers': '15',
                'Kp/DetectorStrategy': '8',
            }],
            remappings=stereo_remappings + [
                ('odom', '/rov/stereo/rtabmap/odom'),
            ],
        ),

        # ── RTAB-Map SLAM ───────────────────────────────────
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[rtabmap_params],
            remappings=stereo_remappings + [
                ('odom', '/rov/stereo/rtabmap/odom'),
                ('cloud_map', '/rov/stereo/rtabmap/cloud_map'),
                ('grid_map', '/rov/stereo/rtabmap/grid_map'),
                ('mapData', '/rov/stereo/rtabmap/mapData'),
                ('mapPath', '/rov/stereo/rtabmap/map_path'),
            ],
        ),

        # ── Post-processing ─────────────────────────────────
        Node(
            package='rov_stereo_postproc',
            executable='cloud_filter_node',
            name='cloud_filter',
            output='screen',
        ),
        Node(
            package='rov_stereo_postproc',
            executable='mesh_export_node.py',
            name='mesh_export',
            output='screen',
        ),
        Node(
            package='rov_stereo_postproc',
            executable='web_viewer_node.py',
            name='web_viewer',
            output='screen',
        ),
        Node(
            package='rov_stereo_postproc',
            executable='system_status_node.py',
            name='system_status',
            parameters=[{'imu_mode': imu_mode}],
            output='screen',
        ),

        # ── Foxglove Bridge ─────────────────────────────────
        Node(
            package='foxglove_bridge',
            executable='foxglove_bridge',
            name='foxglove_bridge',
            parameters=[{
                'port': 8765,
                'address': '0.0.0.0',
                'send_buffer_limit': 10000000,
            }],
            output='screen',
        ),
    ])
