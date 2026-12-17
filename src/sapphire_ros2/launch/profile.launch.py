"""Sapphire ROS 2 launch file."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config_file = DeclareLaunchArgument(
        'config_file',
        default_value='',
        description='Path to a sensor profile, or to params.toml when sensor_file is given',
    )
    sensor_file = DeclareLaunchArgument(
        'sensor_file', default_value='', description='Registered LiDAR and IMU profile',
    )
    lidar_topic = DeclareLaunchArgument(
        'lidar_topic',
        default_value='/front_lidar',
        description='Remap the lidar/points input when the profile uses that topic',
    )
    imu_topic = DeclareLaunchArgument(
        'imu_topic',
        default_value='/front_lidar/imu',
        description='Remap the imu/data input when the profile uses that topic',
    )
    odom_topic = DeclareLaunchArgument(
        'odom_topic',
        default_value='/sapphire/odometry',
        description='Odometry output topic',
    )
    deskewed_topic = DeclareLaunchArgument(
        'deskewed_topic',
        default_value='/sapphire/deskewed',
        description='Deskewed point-cloud output topic',
    )
    laser_scan_topic = DeclareLaunchArgument(
        'laser_scan_topic',
        default_value='/sapphire/laser_scan',
        description='2D scan output topic, expressed in pose_frame',
    )
    laser_scan_world_topic = DeclareLaunchArgument(
        'laser_scan_world_topic',
        default_value='/sapphire/laser_scan_world',
        description='Diagnostic scan re-expressed in world_frame',
    )
    trajectory_topic = DeclareLaunchArgument(
        'trajectory_topic',
        default_value='/sapphire/trajectory',
        description='Trajectory path output topic',
    )
    pgo_map_topic = DeclareLaunchArgument(
        'pgo_map_topic',
        default_value='/sapphire/pgo/map',
        description='Pose-graph map output topic',
    )
    pgo_graph_topic = DeclareLaunchArgument(
        'pgo_graph_topic',
        default_value='/sapphire/pgo/graph',
        description='Pose-graph marker output topic',
    )
    world_frame = DeclareLaunchArgument(
        'world_frame',
        default_value='map',
        description='World frame used by poses and point clouds',
    )
    lidar_frame = DeclareLaunchArgument(
        'lidar_frame',
        default_value='lidar',
        description='LiDAR frame name',
    )
    imu_frame = DeclareLaunchArgument(
        'imu_frame',
        default_value='imu',
        description='IMU frame name',
    )
    pose_frame = DeclareLaunchArgument(
        'pose_frame',
        default_value='lidar',
        choices=['lidar', 'imu', 'base'],
        description='Frame used for odometry, TF, path, and TUM output',
    )
    lidar_time_offset = DeclareLaunchArgument(
        'lidar_time_offset',
        default_value='0.0',
        description='LiDAR clock offset in seconds',
    )
    imu_time_offset = DeclareLaunchArgument(
        'imu_time_offset',
        default_value='0.0',
        description='IMU clock offset in seconds',
    )
    # Defaults must stay in sync with LaserScanParams in
    # include/sapphire_ros2/conversion.hpp: both sides parse the same decimals.
    laser_scan_float_parameters = [
        ('laser_scan_z_below', '0.10', 'Keep world z >= pose z - this value, in metres'),
        ('laser_scan_z_above', '1.00', 'Keep world z <= pose z + this value, in metres'),
        ('laser_scan_z_offset', '0.0', 'Shift the slab relative to the pose origin, in metres'),
        ('laser_scan_angle_min', '-3.141592653589793', 'Scan start angle in pose_frame, in radians'),
        ('laser_scan_angle_max', '3.141592653589793', 'Scan end angle in pose_frame, in radians'),
        ('laser_scan_angle_increment', '0.004363323129985824',
         'Angular width of one scan bin, in radians (0.25 degrees)'),
        ('laser_scan_range_min', '0.3', 'Drop readings below this range, in metres'),
        ('laser_scan_range_max', '50.0', 'Drop readings above this range, in metres'),
    ]
    laser_scan_bool_parameters = [
        ('publish_laser_scan_world', 'true', 'Publish the diagnostic world-frame scan'),
    ]
    laser_scan_args = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, description in laser_scan_float_parameters + laser_scan_bool_parameters
    ]
    trajectory_output = DeclareLaunchArgument(
        'trajectory_output',
        default_value='',
        description='TUM output path override; empty uses the TOML value',
    )
    map_directory = DeclareLaunchArgument(
        'map_directory',
        default_value='',
        description='Method B map directory; caller must pass a path that does not exist yet',
    )
    use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use /clock during bag playback or simulation',
    )
    rviz = DeclareLaunchArgument(
        'rviz',
        default_value='false',
        description='Start RViz2',
    )
    rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution([
            FindPackageShare('sapphire_ros2'),
            'launch',
            'display.rviz',
        ]),
        description='RViz2 configuration file',
    )
    rviz_image_topic = DeclareLaunchArgument(
        'rviz_image_topic',
        default_value='/camera/image_raw',
        description='Image topic used by the RViz2 display',
    )

    sapphire_parameters = {
        'config_file': LaunchConfiguration('config_file'),
        'sensor_file': ParameterValue(LaunchConfiguration('sensor_file'), value_type=str),
        'world_frame': LaunchConfiguration('world_frame'),
        'lidar_frame': LaunchConfiguration('lidar_frame'),
        'imu_frame': LaunchConfiguration('imu_frame'),
        'pose_frame': LaunchConfiguration('pose_frame'),
        'lidar_time_offset': ParameterValue(
            LaunchConfiguration('lidar_time_offset'),
            value_type=float,
        ),
        'imu_time_offset': ParameterValue(
            LaunchConfiguration('imu_time_offset'),
            value_type=float,
        ),
        'trajectory_output': LaunchConfiguration('trajectory_output'),
        'map_directory': LaunchConfiguration('map_directory'),
        'use_sim_time': ParameterValue(
            LaunchConfiguration('use_sim_time'),
            value_type=bool,
        ),
    }
    for name, _, _ in laser_scan_float_parameters:
        sapphire_parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=float)
    for name, _, _ in laser_scan_bool_parameters:
        sapphire_parameters[name] = ParameterValue(LaunchConfiguration(name), value_type=bool)

    sapphire_node = Node(
        package='sapphire_ros2',
        executable='sapphire_ros_node',
        name='sapphire_ros',
        output='screen',
        parameters=[sapphire_parameters],
        remappings=[
            ('lidar/points', LaunchConfiguration('lidar_topic')),
            ('imu/data', LaunchConfiguration('imu_topic')),
            ('sapphire/odometry', LaunchConfiguration('odom_topic')),
            ('sapphire/deskewed', LaunchConfiguration('deskewed_topic')),
            ('sapphire/laser_scan', LaunchConfiguration('laser_scan_topic')),
            ('sapphire/laser_scan_world', LaunchConfiguration('laser_scan_world_topic')),
            ('sapphire/trajectory', LaunchConfiguration('trajectory_topic')),
            ('sapphire/pgo/map', LaunchConfiguration('pgo_map_topic')),
            ('sapphire/pgo/graph', LaunchConfiguration('pgo_graph_topic')),
        ],
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{
            'use_sim_time': ParameterValue(
                LaunchConfiguration('use_sim_time'),
                value_type=bool,
            ),
        }],
        remappings=[
            ('visualization_marker_array',
             LaunchConfiguration('pgo_graph_topic')),
            ('image_raw', LaunchConfiguration('rviz_image_topic')),
        ],
    )

    return LaunchDescription([
        config_file,
        sensor_file,
        lidar_topic,
        imu_topic,
        odom_topic,
        deskewed_topic,
        laser_scan_topic,
        laser_scan_world_topic,
        trajectory_topic,
        pgo_map_topic,
        pgo_graph_topic,
        world_frame,
        lidar_frame,
        imu_frame,
        pose_frame,
        lidar_time_offset,
        imu_time_offset,
        *laser_scan_args,
        trajectory_output,
        map_directory,
        use_sim_time,
        rviz,
        rviz_config,
        rviz_image_topic,
        sapphire_node,
        rviz_node,
    ])
