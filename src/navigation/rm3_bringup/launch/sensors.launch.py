import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def load_yaml(path):
    with open(path, 'r', encoding='utf-8') as stream:
        return yaml.safe_load(stream)


def generate_launch_description():
    share = get_package_share_directory('rm3_bringup')
    bynav_share = get_package_share_directory('bynav_ros_driver')
    declarations = [
        DeclareLaunchArgument('start_lidar', default_value='true'),
        DeclareLaunchArgument('start_bynav', default_value='true'),
        DeclareLaunchArgument('bynav_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('bynav_baud', default_value='460800'),
        DeclareLaunchArgument('bynav_imu_rate', default_value='125'),
        DeclareLaunchArgument(
            'imu_raw_topic', default_value='/bynav/imu/data_raw'),
        DeclareLaunchArgument('imu_topic', default_value='/imu/data'),
        DeclareLaunchArgument('imu_frequency', default_value='125.0'),
    ]

    lidar = Node(
        package='rslidar_sdk', executable='rslidar_sdk_node',
        name='rslidar_sdk', output='screen',
        parameters=[{'config_path': os.path.join(share, 'config', 'rslidar.yaml')}],
        condition=IfCondition(LaunchConfiguration('start_lidar')))

    rs_to_velodyne = Node(
        package='rs_to_velodyne', executable='rs_to_velodyne_node',
        name='rs_to_velodyne', output='screen',
        parameters=[{
            'input_topic': '/rslidar_points',
            'output_topic': '/velodyne_points',
            'output_frame': 'velodyne',
            'front_topic': '/navigation/front_points',
            # Aligned axes, lidar mounted 0.24 m ahead of base_link.
            'front_min_x': -0.24,
        }],
        condition=IfCondition(LaunchConfiguration('start_lidar')))

    # ByNav is used only as an IMU. GNSS position/velocity/odometry handlers
    # and their receiver log commands are intentionally not loaded.
    bynav = Node(
        package='bynav_ros_driver', executable='bynav_ros_driver_exe',
        namespace='bynav', name='bynav_ros_driver', output='screen',
        parameters=[
            load_yaml(os.path.join(bynav_share, 'config', 'std_msg_topics.yaml')),
            load_yaml(os.path.join(bynav_share, 'config', 'supported_imus.yaml')),
            load_yaml(os.path.join(bynav_share, 'config', 'ntrip_parameters.yaml')),
            load_yaml(os.path.join(bynav_share, 'config', 'nmea_parameters.yaml')),
            load_yaml(os.path.join(share, 'config', 'bynav_handlers.yaml')),
            load_yaml(os.path.join(share, 'config', 'bynav_init_commands.yaml')),
            {
                'oem7_msg_decoder': 'Oem7MessageDecoder',
                'oem7_max_io_errors': 3,
                'oem7_if': 'Oem7ReceiverPort',
                'oem7_port_name': LaunchConfiguration('bynav_port'),
                'oem7_port_baud': ParameterValue(
                    LaunchConfiguration('bynav_baud'), value_type=int),
                'imu_rate': ParameterValue(
                    LaunchConfiguration('bynav_imu_rate'), value_type=int),
                # Receiver-specific RAWIMUSX scale factors used by the
                # working ROS 1 ByNav configuration. Do not auto-detect
                # these: the generic IMU table gives different units for
                # this receiver/firmware combination.
                'imu_gyro_scale_factor': 3.0517578125e-05,
                'imu_accel_scale_factor': 3.74094009399414e-06,
                'oem_strict_receiver_init': True,
                'oem_publish_unknown_oem7raw': False,
            },
        ],
        condition=IfCondition(LaunchConfiguration('start_bynav')))

    imu_corrector = Node(
        package='rm3_bringup', executable='imu_corrector',
        name='imu_corrector', output='screen',
        parameters=[{
            'imu_frequency': ParameterValue(
                LaunchConfiguration('imu_frequency'), value_type=float),
            'input_topic': LaunchConfiguration('imu_raw_topic'),
            'output_topic': LaunchConfiguration('imu_topic'),
        }],
        condition=IfCondition(LaunchConfiguration('start_bynav')))
    return LaunchDescription(
        declarations + [lidar, rs_to_velodyne, bynav, imu_corrector])
