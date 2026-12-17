"""Sapphire odometry + stereo camera and dual-LiDAR observations -> local elevation."""
from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'lidar_mode': 'dual', 'lidar_topic': '/front_lidar',
        'rear_lidar_topic': '/rear_lidar', 'imu_topic': '/front_lidar/imu',
        'dual_lidar_sync_tolerance_sec': '0.02',
        'elevation_cloud_enabled': 'true', 'prior_pgo_enabled': 'false',
        'elevation_cloud_topic': '/sapphire/elevation_cloud',
        'parent_map_frame': 'map',
        'map_frame': 'sapphire_map', 'odom_frame': 'sapphire_odom',
        'base_frame': 'sapphire_base_link', 'lidar_frame': 'rslidar_head',
        'base_yaw_frame': 'base_yaw',
        'use_sim_time': 'false', 'map_directory': '',
        'calibration_file': PathJoinSubstitution([
            FindPackageShare('sapphire_ros2'), 'config', 'calibration_results_s100.yaml']),
    }
    localization_keys = list(defaults)
    defaults.update({'start_localization':'true','height_trace':'false','project_fdm_pose':'false','compact_height_map':'false','camera_frame':'base_link',
                     'depth_cloud_topic':'/stereo/rgb_pointcloud', 'odometry_topic':'/sapphire/odometry',
                     'lidar_cloud_enabled':'true','lidar_noise_multiplier':'1.0','lidar_height_filter_enabled':'true',
                     'spatial_history_enabled':'true','history_max_age_seconds':'0.0','initial_ground_offset':'0.38',
                     'scan_window_seconds':'0.5',
                     'mean_fill_enabled':'false','mean_fill_radius_cells':'1','mean_fill_min_neighbors':'1','mean_fill_max_radius_cells':'0',
                     'outlier_filter_enabled':'true'})
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    localization = IncludeLaunchDescription(PythonLaunchDescriptionSource(
        PathJoinSubstitution([FindPackageShare('sapphire_ros2'), 'launch', 'sapphire.launch.py'])),
        condition=IfCondition(LaunchConfiguration('start_localization')),
        launch_arguments={**{k: LaunchConfiguration(k) for k in localization_keys},
                          'odom_topic': LaunchConfiguration('odometry_topic')}.items())
    mapping = Node(package='lidar_elevation', executable='lidar_elevation_node',
                   output='screen', parameters=[{
                       'map_frame': LaunchConfiguration('odom_frame'),
                       'output_frame': LaunchConfiguration('base_yaw_frame'),
                       'project_fdm_pose': ParameterValue(LaunchConfiguration('project_fdm_pose'), value_type=bool),
                       'compact_height_map': ParameterValue(LaunchConfiguration('compact_height_map'), value_type=bool),
                       'height_trace': ParameterValue(LaunchConfiguration('height_trace'), value_type=bool),
                       'spatial_history_enabled': ParameterValue(LaunchConfiguration('spatial_history_enabled'), value_type=bool),
                       'initial_ground_offset': ParameterValue(LaunchConfiguration('initial_ground_offset'), value_type=float),
                       'history_max_age_seconds': ParameterValue(LaunchConfiguration('history_max_age_seconds'), value_type=float),
                       'mean_fill_enabled': ParameterValue(LaunchConfiguration('mean_fill_enabled'), value_type=bool),
                       'outlier_filter_enabled': ParameterValue(LaunchConfiguration('outlier_filter_enabled'), value_type=bool),
                       'mean_fill_radius_cells': ParameterValue(LaunchConfiguration('mean_fill_radius_cells'), value_type=int),
                       'mean_fill_max_radius_cells': ParameterValue(LaunchConfiguration('mean_fill_max_radius_cells'), value_type=int),
                       'mean_fill_min_neighbors': ParameterValue(LaunchConfiguration('mean_fill_min_neighbors'), value_type=int),
                       'odometry_topic': LaunchConfiguration('odometry_topic'),
                       'camera_frame': LaunchConfiguration('camera_frame'),
                       'camera_to_base': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                       'depth_cloud_topic': LaunchConfiguration('depth_cloud_topic'),
                       'lidar_cloud_enabled': ParameterValue(LaunchConfiguration('lidar_cloud_enabled'), value_type=bool),
                       'lidar_cloud_topic': LaunchConfiguration('elevation_cloud_topic'),
                       'lidar_noise_multiplier': ParameterValue(LaunchConfiguration('lidar_noise_multiplier'), value_type=float),
                       'lidar_height_filter_enabled': ParameterValue(LaunchConfiguration('lidar_height_filter_enabled'), value_type=bool),
                       'base_frame': LaunchConfiguration('base_frame'),
                       'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
                       'map_length': 11.0, 'resolution': 0.05,
                       'scan_window_seconds': ParameterValue(LaunchConfiguration('scan_window_seconds'), value_type=float),
                       'height_map_resolution': 0.1,
                   }])
    return LaunchDescription(args + [localization, mapping])
