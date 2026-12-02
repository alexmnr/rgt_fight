from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rgt_choreography.cell import share


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bridge', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('bridge_port', default_value='8765'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('rgt_choreography') / 'launch/mock_scene.launch.py')),
            launch_arguments={'bridge': LaunchConfiguration('bridge'),
                              'bridge_port': LaunchConfiguration('bridge_port')}.items()),
        Node(package='rgt_choreography', executable='editor', output='screen'),
    ])
