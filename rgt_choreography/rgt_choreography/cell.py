"""Reuse the installed cell assets; always expand robot Xacros as mock hardware."""
import hashlib
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro


ATTACHMENTS = {'lightsaber_blue': 'nex10', 'lightsaber_red': 'ur20'}


def share(package):
    return Path(get_package_share_directory(package))


def robot_metadata(name, description):
    root = ET.fromstring(description)
    controls = root.findall('ros2_control')
    # if not controls or any(c.findtext('hardware/plugin') != 'mock_components/GenericSystem'
    #                        for c in controls):
    #     raise ValueError(f'{name}: choreography requires GenericSystem mock hardware')
    urdf_joints = {j.attrib['name']: j for j in root.findall('joint')}
    joints = []
    for control in controls:
        for command_joint in control.findall('joint'):
            if command_joint.find("command_interface[@name='position']") is None:
                continue
            joint_name = command_joint.attrib['name']
            joint = urdf_joints[joint_name]
            limit = joint.find('limit')
            if limit is None or 'lower' not in limit.attrib or 'upper' not in limit.attrib:
                raise ValueError(f'{joint_name}: finite URDF position limits required')
            initial = command_joint.findtext("state_interface[@name='position']/param[@name='initial_value']")
            joints.append({'name': joint_name, 'lower': float(limit.attrib['lower']),
                           'upper': float(limit.attrib['upper']), 'initial': float(initial or 0)})
    if len(joints) != 6 or len({j['name'] for j in joints}) != 6:
        raise ValueError(f'{name}: expected six distinct position joints')
    return {'name': name, 'joints': joints}


def scene_metadata():
    scene_description = xacro.process_file(str(share('rgt_manager') / 'urdf/rgt.xacro')).toxml()
    config = (share('rgt_manager') / 'config/config.yaml').read_bytes()
    return {'package': 'rgt_manager', 'config': 'config.yaml', 'urdf': 'rgt.xacro',
            'config_sha256': hashlib.sha256(config).hexdigest(),
            'urdf_sha256': hashlib.sha256(scene_description.encode()).hexdigest(),
            'attachments': dict(ATTACHMENTS)}


def generate_cell():
    descriptions = {
        'ur20': xacro.process_file(str(share('ur_bringup') / 'urdf/ur.urdf.xacro'), mappings={
            'model': 'ur20', 'tf_prefix': 'ur20_', 'use_mock_hardware': 'true',
            'kinematics_params': str(share('ur_description') / 'config/ur20/default_kinematics.yaml'),
        }).toxml(),
        'nex10': xacro.process_file(str(share('ynx_description') / 'urdf/nex10/nex10.urdf.xacro'),
                                    mappings={'tf_prefix': 'nex10_', 'use_mock_hardware': 'true',
                                              'use_ft_sensor': 'false'}).toxml(),
    }
    metadata = {'version': 1, 'robots': [robot_metadata(n, xml) for n, xml in descriptions.items()],
                'scene': scene_metadata()}
    return descriptions, metadata
