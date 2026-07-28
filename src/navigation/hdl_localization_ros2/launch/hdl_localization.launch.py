from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    share = get_package_share_directory('hdl_localization_ros2')
    rm3_share = get_package_share_directory('rm3_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('map_name', default_value='map'),
        DeclareLaunchArgument('globalmap_pcd', default_value=[rm3_share, '/maps/', LaunchConfiguration('map_name'), '.pcd']),
        Node(package='hdl_localization_ros2', executable='hdl_localization_node',
             name='hdl_localization', output='screen',
             parameters=[os.path.join(share, 'config', 'rm3.yaml'),
                         {'globalmap_pcd': LaunchConfiguration('globalmap_pcd')}])
    ])
