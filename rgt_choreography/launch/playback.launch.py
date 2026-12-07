from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from rgt_choreography.cell import share


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('file', description='Absolute path to compiled playback JSON'),
        DeclareLaunchArgument('speed', default_value='1.0'),
        DeclareLaunchArgument('bridge', default_value='false', choices=['true', 'false']),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(share('rgt_choreography') / 'launch/mock_scene.launch.py')),
            launch_arguments={'bridge': LaunchConfiguration('bridge')}.items()),
        Node(package='rgt_choreography', executable='play', output='screen',
             arguments=[LaunchConfiguration('file'), '--mode', 'forward',
                        '--speed', LaunchConfiguration('speed')]),
    ])
