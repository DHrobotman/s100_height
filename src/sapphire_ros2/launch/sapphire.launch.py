"""
Sapphire SLAM — ROS2 launch file

Usage:
  ros2 launch sapphire_ros2 sapphire.launch.py
  ros2 launch sapphire_ros2 sapphire.launch.py lidar_mode:=dual
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    sim_time_arg = DeclareLaunchArgument("use_sim_time", default_value="false")
    # Arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('sapphire_ros2'),
            'cfg',
            'params.toml',
        ]),
        description='Sapphire core algorithm TOML configuration'
    )
    lidar_topic_arg = DeclareLaunchArgument(
        'lidar_topic',
        default_value='/front_lidar',
        description='LiDAR pointcloud topic'
    )
    rear_lidar_topic_arg = DeclareLaunchArgument(
        'rear_lidar_topic',
        default_value='/rear_lidar',
        description='Rear RSAIRY pointcloud topic used in dual mode'
    )
    lidar_mode_arg = DeclareLaunchArgument(
        'lidar_mode',
        default_value='front',
        description="'front' for conservative bring-up, 'dual' to fuse both RSAIRY scans"
    )
    dual_lidar_sync_tolerance_arg = DeclareLaunchArgument(
        'dual_lidar_sync_tolerance_sec',
        default_value='0.02',
        description='Deprecated. Native multi-LiDAR input uses point timestamps.'
    )
    elevation_cloud_enabled_arg = DeclareLaunchArgument(
        'elevation_cloud_enabled',
        default_value='true',
        description='Publish cropped full-resolution deskewed cloud for local elevation mapping'
    )
    elevation_cloud_topic_arg = DeclareLaunchArgument(
        'elevation_cloud_topic',
        default_value='/sapphire/elevation_cloud',
        description='Full-resolution deskewed LiDAR elevation cloud topic'
    )
    calibration_file_arg = DeclareLaunchArgument(
        'calibration_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('sapphire_ros2'), 'config',
            'calibration_results_s100.yaml',
        ]),
        description='Validated S100 LiDAR/IMU extrinsic YAML'
    )
    imu_topic_arg = DeclareLaunchArgument(
        'imu_topic',
        default_value='/front_lidar/imu',
        description='IMU data topic'
    )
    odom_topic_arg = DeclareLaunchArgument(
        'odom_topic',
        default_value='/sapphire/odometry',
        description='Odometry output topic'
    )
    acc_scale_arg = DeclareLaunchArgument(
        'acc_scale',
        default_value='9.80665',
        description='Scale RSAIRY IMU acceleration from g to m/s^2'
    )
    parent_map_frame_arg = DeclareLaunchArgument(
        'parent_map_frame',
        default_value='map',
        description='Parent global frame for sapphire_map (empty to disable)'
    )
    map_frame_arg = DeclareLaunchArgument(
        'map_frame',
        default_value='sapphire_map',
        description='Global map frame used by PGO and map->odom TF'
    )
    odom_frame_arg = DeclareLaunchArgument(
        'odom_frame',
        default_value='sapphire_odom',
        description='Continuous local odometry frame used by odometry, TF, and deskewed clouds'
    )
    base_frame_arg = DeclareLaunchArgument(
        'base_frame',
        default_value='sapphire_base_link',
        description='Calibrated robot base frame used by odometry and TF'
    )
    lidar_frame_arg = DeclareLaunchArgument(
        'lidar_frame',
        default_value='rslidar_head',
        description='LiDAR child frame used by odometry and TF'
    )
    base_yaw_frame_arg = DeclareLaunchArgument(
        'base_yaw_frame',
        default_value='base_yaw',
        description='Yaw-only base frame used for local elevation maps'
    )

    # Node
    sapphire_node = Node(
        package='sapphire_ros2',
        executable='sapphire_ros_node',
        name='sapphire_ros',
        output='screen',
        parameters=[{
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'config_file': LaunchConfiguration('config_file'),
            'prior_pgo_enabled': ParameterValue(LaunchConfiguration('prior_pgo_enabled'), value_type=bool),
            'sensor_file': PathJoinSubstitution([FindPackageShare('sapphire_ros2'), 'cfg', 'sensors', 'L2Airy.toml']),
            'map_directory': LaunchConfiguration('map_directory'),
            'acc_scale': ParameterValue(
                LaunchConfiguration('acc_scale'), value_type=float
            ),
            'lidar_mode': LaunchConfiguration('lidar_mode'),
            'elevation_cloud.enabled': ParameterValue(
                LaunchConfiguration('elevation_cloud_enabled'), value_type=bool
            ),
            'calibration.file': LaunchConfiguration('calibration_file'),
            'calibration.required': True,
            'imu_guard.max_accel_mps2': 120.0,
            'imu_guard.max_gyro_radps': 20.0,
            'parent_map_frame': LaunchConfiguration('parent_map_frame'),
            'map_frame': LaunchConfiguration('map_frame'),
            'odom_frame': LaunchConfiguration('odom_frame'),
            'base_frame': LaunchConfiguration('base_frame'),
            'lidar_frame': LaunchConfiguration('lidar_frame'),
            'base_yaw_frame': LaunchConfiguration('base_yaw_frame'),
        }],
        remappings=[
            ('lidar/points', LaunchConfiguration('lidar_topic')),
            ('lidar/rear_points', LaunchConfiguration('rear_lidar_topic')),
            ('imu/data', LaunchConfiguration('imu_topic')),
            ('sapphire/odometry', LaunchConfiguration('odom_topic')),
            ('sapphire/elevation_cloud', LaunchConfiguration('elevation_cloud_topic')),
        ],
        additional_env={
            'OMP_NUM_THREADS': '2',
            'OMP_WAIT_POLICY': 'PASSIVE',
        },
    )

    return LaunchDescription([
        sim_time_arg,
        DeclareLaunchArgument('map_directory', default_value=''),
        DeclareLaunchArgument('prior_pgo_enabled', default_value='false'),
        config_file_arg,
        lidar_topic_arg,
        rear_lidar_topic_arg,
        lidar_mode_arg,
        dual_lidar_sync_tolerance_arg,
        elevation_cloud_enabled_arg,
        elevation_cloud_topic_arg,
        calibration_file_arg,
        imu_topic_arg,
        odom_topic_arg,
        acc_scale_arg,
        parent_map_frame_arg,
        map_frame_arg,
        odom_frame_arg,
        base_frame_arg,
        lidar_frame_arg,
        base_yaw_frame_arg,
        sapphire_node,
    ])
