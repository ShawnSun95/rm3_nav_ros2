import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rm3_bringup')
    nav2_share = get_package_share_directory('nav2_bringup')
    hdl_share = get_package_share_directory('hdl_localization_ros2')
    workspace = os.environ.get('RM3_NAV_WORKSPACE', '/home/nvidia/rm3_nav_ros2')
    maps_dir = os.path.join(workspace, 'maps')

    declarations = [
        DeclareLaunchArgument('map', default_value=os.path.join(maps_dir, 'map.yaml')),
        DeclareLaunchArgument('globalmap_pcd', default_value=os.path.join(maps_dir, 'map.pcd')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('points_topic', default_value='/velodyne_points'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('lidar_frame', default_value='velodyne'),
        DeclareLaunchArgument('use_imu', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(share, 'rviz', 'nav.rviz')),
        DeclareLaunchArgument('waypoint_marker_scale', default_value='2.0'),
    ]

    static_lidar = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_to_lidar',
        arguments=['--x', '0.24', '--y', '0', '--z', '0.46',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', LaunchConfiguration('base_frame'),
                   '--child-frame-id', LaunchConfiguration('lidar_frame')])
    static_imu = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_to_imu',
        arguments=['--x', '0.24', '--y', '0', '--z', '0.13',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', LaunchConfiguration('base_frame'),
                   '--child-frame-id', 'imu_link'])
    localization = Node(
        package='hdl_localization_ros2', executable='hdl_localization_node',
        name='hdl_localization', output='screen',
        parameters=[os.path.join(hdl_share, 'config', 'rm3.yaml'), {
            'globalmap_pcd': LaunchConfiguration('globalmap_pcd'),
            'points_topic': LaunchConfiguration('points_topic'),
            'imu_topic': LaunchConfiguration('imu_topic'),
            'map_frame': LaunchConfiguration('map_frame'),
            'odom_frame': LaunchConfiguration('odom_frame'),
            'base_frame': LaunchConfiguration('base_frame'),
            'lidar_frame': LaunchConfiguration('lidar_frame'),
            'odom_topic': '/ndt/odom',
            'use_imu': LaunchConfiguration('use_imu'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }])
    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server',
        output='screen', parameters=[LaunchConfiguration('params_file'), {
            'yaml_filename': LaunchConfiguration('map'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }])
    map_lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map', output='screen',
        parameters=[{'autostart': True, 'node_names': ['map_server'],
                     'use_sim_time': LaunchConfiguration('use_sim_time')}])
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': 'true', 'use_composition': 'False',
        }.items())
    collision_monitor = Node(
        package='nav2_collision_monitor', executable='collision_monitor',
        name='collision_monitor', output='screen',
        parameters=[LaunchConfiguration('params_file'), {
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }])
    collision_lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_collision_monitor', output='screen',
        parameters=[{'autostart': True, 'node_names': ['collision_monitor'],
                     'use_sim_time': LaunchConfiguration('use_sim_time')}])
    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2', output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('rviz')))
    waypoint_marker_scaler = Node(
        package='rm3_bringup', executable='waypoint_marker_scaler',
        name='waypoint_marker_scaler', output='screen',
        parameters=[{
            'scale_factor': LaunchConfiguration('waypoint_marker_scale'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }])

    # Bring the static map fully active before starting the Nav2 stack. Starting
    # every lifecycle node at once can starve the map lifecycle service on the
    # Jetson, leaving map_server configured but inactive and /map unpublished.
    delayed_navigation = TimerAction(
        period=3.0,
        actions=[navigation, collision_monitor, collision_lifecycle,
                 waypoint_marker_scaler, rviz])

    return LaunchDescription(declarations + [
        static_lidar, static_imu, localization, map_server,
        map_lifecycle, delayed_navigation])
