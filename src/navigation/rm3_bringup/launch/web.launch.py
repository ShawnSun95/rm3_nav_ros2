import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rm3_bringup')
    web_dir = os.path.join(share, 'web')

    return LaunchDescription([
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('rosbridge_port'),
                'address': '0.0.0.0',
                'authenticate': False,
            }],
        ),
        Node(
            package='rosapi',
            executable='rosapi_node',
            name='rosapi',
            output='screen',
        ),
        ExecuteProcess(
            cmd=[
                'python3', '-m', 'http.server',
                LaunchConfiguration('web_port'),
                '--bind', '0.0.0.0',
                '--directory', web_dir,
            ],
            name='rm3_web_server',
            output='screen',
        ),
    ])
