from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_maps = Path.home() / 'rm3_nav_ros2' / 'maps'
    return LaunchDescription([
        DeclareLaunchArgument(
            'pcd_file', default_value=str(default_maps / 'map.pcd')),
        DeclareLaunchArgument(
            'map_output', default_value=str(default_maps / 'map')),
        Node(
            package='pcd2grid', executable='pcd2grid_node',
            name='pcd2grid', output='screen',
            parameters=[{
                'file_path': LaunchConfiguration('pcd_file'),
                'map_save_path': LaunchConfiguration('map_output'),
                'frame_id': 'map',
                'filter_leaf_size_m': 0.02,
                'pointcloud_min_z': -100.0,
                'pointcloud_max_z': 100.0,
                'occupancy_min_z': 0.2,
                'occupancy_max_z': 1.8,
                'occupancy_2d_ground_relative': True,
                'resolution': 0.05,
                'compress_map': True,
                'unknown_as_free': True,
                'latch': True,
                'auto_save': True,
                'auto_exit': True,
            }],
        ),
    ])
