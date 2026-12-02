"""Mock-only scene, with no choreography command producer."""
import os
import tempfile
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from rgt_choreography.cell import generate_cell


def setup(context):
    descriptions, metadata = generate_cell()
    nodes = []
    for robot in metadata['robots']:
        name = robot['name']
        config = {
            f'/{name}/controller_manager': {'ros__parameters': {
                'update_rate': 250,
                'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
                'forward_position_controller': {'type': 'forward_command_controller/ForwardCommandController'},
            }},
            f'/{name}/forward_position_controller': {'ros__parameters': {
                'joints': [j['name'] for j in robot['joints']], 'interface_name': 'position',
            }},
        }
        handle, path = tempfile.mkstemp(prefix=f'rgt_choreography_{name}_', suffix='.yaml')
        with os.fdopen(handle, 'w') as stream:
            yaml.safe_dump(config, stream)
        def cleanup(ctx, *args, filename=path, **kwargs):
            os.unlink(filename)
            return []
        nodes.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])))
        description = {'robot_description': ParameterValue(descriptions[name], value_type=str)}
        nodes.extend([
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 namespace=name, parameters=[description, {'publish_frequency': 250.0}]),
            Node(package='controller_manager', executable='ros2_control_node', namespace=name,
                 parameters=[path], output='screen'),
            Node(package='controller_manager', executable='spawner', namespace=name,
                 arguments=['joint_state_broadcaster', 'forward_position_controller',
                            '--controller-manager-timeout', '60', '--param-file', path], output='screen'),
        ])
    nodes.extend([
        Node(package='rgt_manager', executable='rgt_manager', output='screen'),
        Node(package='foxglove_bridge', executable='foxglove_bridge',
             condition=IfCondition(LaunchConfiguration('bridge')), output='screen',
             parameters=[{'port': ParameterValue(LaunchConfiguration('bridge_port'), value_type=int),
                          'capabilities': ['clientPublish', 'services', 'parameters', 'assets'],
                          'client_topic_whitelist': ['/rgt_choreography/preview'],
                          'service_whitelist': ['/rgt_choreography/.*']}]),
    ])
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bridge', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('bridge_port', default_value='8765'),
        OpaqueFunction(function=setup),
    ])
