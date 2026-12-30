import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    fast_lio_share = get_package_share_directory('fast_lio')
    patchworkpp_share = get_package_share_directory('patchworkpp')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_patchwork = LaunchConfiguration('use_patchwork')
    rviz = LaunchConfiguration('rviz')
    fast_lio_params = LaunchConfiguration('fast_lio_params')
    patchworkpp_params = LaunchConfiguration('patchworkpp_params')
    map_file_path = LaunchConfiguration('map_file_path')
    nonground_map_file_path = LaunchConfiguration('nonground_map_file_path')
    base_link_height = LaunchConfiguration('base_link_height')
    base_link_to_body_z = LaunchConfiguration('base_link_to_body_z')
    patchwork_sensor_height = ParameterValue(
        PythonExpression([base_link_height, ' + ', base_link_to_body_z]),
        value_type=float)

    fast_lio = Node(
        package='fast_lio',
        executable='fastlio_mapping',
        name='laser_mapping',
        output='screen',
        parameters=[
            fast_lio_params,
            {
                'use_sim_time': use_sim_time,
                'map_file_path': ParameterValue(map_file_path, value_type=str),
                # Publish the additional body-frame cloud only when Patchwork++ needs it.
                'publish.scan_bodyframe_pub_en': ParameterValue(
                    use_patchwork, value_type=bool),
            },
        ],
    )

    patchworkpp = Node(
        package='patchworkpp',
        executable='patchworkpp_node',
        name='patchworkpp_node',
        output='screen',
        condition=IfCondition(use_patchwork),
        parameters=[
            patchworkpp_params,
            {
                'use_sim_time': use_sim_time,
                'sensor_height': patchwork_sensor_height,
            },
        ],
        remappings=[('pointcloud_topic', '/cloud_registered_body')],
    )

    nonground_map_saver = Node(
        package='patchworkpp',
        executable='nonground_map_saver',
        name='nonground_map_saver',
        output='screen',
        condition=IfCondition(use_patchwork),
        parameters=[{
            'use_sim_time': use_sim_time,
            'output_path': nonground_map_file_path,
            'voxel_size': 0.15,
            'min_range': 1.0,
            'max_range': 50.0,
            'keyframe_translation': 0.5,
            'keyframe_rotation_deg': 5.0,
            'sync_tolerance': 0.03,
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=[
            '-d',
            os.path.join(fast_lio_share, 'rviz', 'fastlio.rviz'),
        ],
        condition=IfCondition(rviz),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'use_patchwork',
            default_value='false',
            description='Run Patchwork++ and build a nonground map'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument(
            'fast_lio_params',
            default_value=os.path.join(
                patchworkpp_share, 'config', 'fast_lio_rm3.yaml')),
        DeclareLaunchArgument(
            'patchworkpp_params',
            default_value=os.path.join(
                patchworkpp_share, 'config', 'patchworkpp_rm3.yaml')),
        DeclareLaunchArgument(
            'map_file_path',
            default_value=os.path.join(
                os.path.expanduser('~'), 'rm3_nav_ros2', 'maps', 'map.pcd')),
        DeclareLaunchArgument(
            'nonground_map_file_path',
            default_value=os.path.join(
                os.path.expanduser('~'), 'rm3_nav_ros2', 'maps',
                'map_nonground.pcd')),
        DeclareLaunchArgument(
            'base_link_height',
            default_value='0.35',
            description='base_link height above ground in metres'),
        DeclareLaunchArgument(
            'base_link_to_body_z',
            default_value='0.13',
            description='base_link to FAST-LIO body/IMU Z translation in metres'),
        fast_lio,
        patchworkpp,
        nonground_map_saver,
        rviz_node,
    ])
