import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(share, name, arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', name)),
        launch_arguments=arguments.items())


def generate_launch_description():
    share = get_package_share_directory('rm3_bringup')
    workspace = os.environ.get('RM3_NAV_WORKSPACE', '/home/nvidia/rm3_nav_ros2')
    maps_dir = os.path.join(workspace, 'maps')
    declarations = [
        # Jetson's on-board mttcan occupies can0; the gs_usb adapter is can1.
        DeclareLaunchArgument('can_port', default_value='can1'),
        DeclareLaunchArgument('bynav_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('bynav_baud', default_value='460800'),
        DeclareLaunchArgument('bynav_imu_rate', default_value='125'),
        DeclareLaunchArgument('start_lidar', default_value='true'),
        DeclareLaunchArgument('start_bynav', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.join(maps_dir, 'map.yaml')),
        DeclareLaunchArgument('globalmap_pcd', default_value=os.path.join(maps_dir, 'map.pcd')),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('web', default_value='true'),
        DeclareLaunchArgument('web_port', default_value='8080'),
    ]
    base = include(share, 'base.launch.py', {
        'can_port': LaunchConfiguration('can_port'),
    })
    sensors = include(share, 'sensors.launch.py', {
        'start_lidar': LaunchConfiguration('start_lidar'),
        'start_bynav': LaunchConfiguration('start_bynav'),
        'bynav_port': LaunchConfiguration('bynav_port'),
        'bynav_baud': LaunchConfiguration('bynav_baud'),
        'bynav_imu_rate': LaunchConfiguration('bynav_imu_rate'),
    })
    navigation = include(share, 'navigation.launch.py', {
        'map': LaunchConfiguration('map'),
        'globalmap_pcd': LaunchConfiguration('globalmap_pcd'),
        'rviz': LaunchConfiguration('rviz'),
    })
    web = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'web.launch.py')),
        launch_arguments={'web_port': LaunchConfiguration('web_port')}.items(),
        condition=IfCondition(LaunchConfiguration('web')))
    return LaunchDescription(declarations + [
        base, sensors, TimerAction(period=3.0, actions=[navigation]),
        web])
