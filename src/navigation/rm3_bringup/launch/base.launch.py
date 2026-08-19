import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    launch_file = os.path.join(
        get_package_share_directory('ranger_bringup'),
        'launch', 'ranger_mini_v3.launch.xml')

    args = [
        # Jetson's on-board mttcan occupies can0; the gs_usb adapter is can1.
        DeclareLaunchArgument('can_port', default_value='can1'),
        DeclareLaunchArgument('robot_model', default_value='ranger_mini_v3'),
        DeclareLaunchArgument('odom_frame', default_value='odom'),
        DeclareLaunchArgument('base_frame', default_value='base_link'),
        DeclareLaunchArgument('base_update_rate', default_value='50'),
        # Wheel odometry provides the continuous local motion used by Nav2.
        DeclareLaunchArgument('wheel_odom_topic', default_value='/wheel/odom'),
    ]
    base = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(launch_file),
        launch_arguments={
            'port_name': LaunchConfiguration('can_port'),
            'robot_model': LaunchConfiguration('robot_model'),
            'odom_frame': LaunchConfiguration('odom_frame'),
            'base_frame': LaunchConfiguration('base_frame'),
            'update_rate': LaunchConfiguration('base_update_rate'),
            'odom_topic_name': LaunchConfiguration('wheel_odom_topic'),
            # NDT publishes map -> base_link directly. Wheel odometry remains
            # available on /wheel/odom for controller velocity feedback, but
            # must not create a second dynamic parent for base_link.
            'publish_odom_tf': 'false',
        }.items())
    # Route every velocity source (Nav2 and teleoperation) through Collision
    # Monitor before the command reaches the Ranger driver.
    protected_base = GroupAction(actions=[
        SetRemap(src='/cmd_vel', dst='/cmd_vel_safe'),
        base,
    ])
    return LaunchDescription(args + [protected_base])
