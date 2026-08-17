from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_maps = Path.home() / 'rm3_nav_ros2' / 'maps'
    return LaunchDescription([
        DeclareLaunchArgument(
            'pcd_file', default_value=str(default_maps / 'map.pcd')),
        DeclareLaunchArgument(
            'map_output', default_value=str(default_maps / 'map')),
        DeclareLaunchArgument('save_z_map', default_value='true'),
        DeclareLaunchArgument('z_color_min', default_value='-1'),
        DeclareLaunchArgument('z_color_max', default_value='1'),
        DeclareLaunchArgument('z_color_min_quantile', default_value='0.02'),
        DeclareLaunchArgument('z_color_max_quantile', default_value='0.98'),
        DeclareLaunchArgument('remove_ground', default_value='true'),
        DeclareLaunchArgument('ground_grid_resolution', default_value='0.4'),
        DeclareLaunchArgument('ground_height_threshold', default_value='0.25'),
        DeclareLaunchArgument('ground_height_quantile', default_value='0.2'),
        DeclareLaunchArgument('ground_neighbor_radius', default_value='1'),
        DeclareLaunchArgument('ground_min_points_per_cell', default_value='3'),
        DeclareLaunchArgument('occupancy_min_z', default_value='0.2'),
        DeclareLaunchArgument('pgm_z_min', default_value='-1.0'),
        DeclareLaunchArgument('pgm_z_max', default_value='1.0'),
        DeclareLaunchArgument('occupancy_max_z', default_value='1.8'),
        DeclareLaunchArgument('resolution', default_value='0.10'),
        Node(
            package='pcd2grid', executable='pcd2grid_z_node',
            name='pcd2grid_z', output='screen',
            parameters=[{
                'file_path': LaunchConfiguration('pcd_file'),
                'map_save_path': LaunchConfiguration('map_output'),
                'frame_id': 'map',
                'filter_leaf_size_m': 0.02,
                'pointcloud_min_z': -100.0,
                'pointcloud_max_z': 100.0,
                'occupancy_min_z': ParameterValue(LaunchConfiguration('occupancy_min_z'), value_type=float),
                'occupancy_max_z': ParameterValue(LaunchConfiguration('occupancy_max_z'), value_type=float),
                'pgm_z_min': ParameterValue(LaunchConfiguration('pgm_z_min'), value_type=float),
                'pgm_z_max': ParameterValue(LaunchConfiguration('pgm_z_max'), value_type=float),
                'occupancy_2d_ground_relative': True,
                'remove_ground': ParameterValue(LaunchConfiguration('remove_ground'), value_type=bool),
                'ground_grid_resolution': ParameterValue(LaunchConfiguration('ground_grid_resolution'), value_type=float),
                'ground_height_threshold': ParameterValue(LaunchConfiguration('ground_height_threshold'), value_type=float),
                'ground_height_quantile': ParameterValue(LaunchConfiguration('ground_height_quantile'), value_type=float),
                'ground_neighbor_radius': ParameterValue(LaunchConfiguration('ground_neighbor_radius'), value_type=int),
                'ground_min_points_per_cell': ParameterValue(LaunchConfiguration('ground_min_points_per_cell'), value_type=int),
                'resolution': ParameterValue(LaunchConfiguration('resolution'), value_type=float),
                'compress_map': True,
                'unknown_as_free': True,
                'latch': True,
                'auto_save': True,
                'save_z_map': ParameterValue(LaunchConfiguration('save_z_map'), value_type=bool),
                'z_color_min': ParameterValue(LaunchConfiguration('z_color_min'), value_type=float),
                'z_color_max': ParameterValue(LaunchConfiguration('z_color_max'), value_type=float),
                'z_color_min_quantile': ParameterValue(LaunchConfiguration('z_color_min_quantile'), value_type=float),
                'z_color_max_quantile': ParameterValue(LaunchConfiguration('z_color_max_quantile'), value_type=float),
                'auto_exit': True,
            }],
        ),
    ])
