"""Explicit live mock verification; never collected by colcon/pytest.

Run against this repository's editor launch, or use --verify-playback against play.
The editor check confirms readiness (which requires GenericSystem) before any write.
"""
import argparse
from copy import deepcopy
import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from tf2_msgs.msg import TFMessage
from controller_manager_msgs.srv import SwitchController
from rgt_choreography_interfaces.msg import Status
from rgt_choreography_interfaces.srv import Project, Transport, PreviewPose
from rgt_choreography.animation import Animation, compile_project, new_project, parse_json


class Probe(Node):
    def __init__(self):
        super().__init__('choreography_integration_probe')
        self.status = None
        self.states = {}
        self.frames = {}
        self.samples = []
        self.commands = {'ur20': [], 'nex10': []}
        self.create_subscription(Status, '/rgt_choreography/status', self.on_status, 100)
        self.create_subscription(TFMessage, '/tf', self.on_tf, 10)
        for name in self.commands:
            self.create_subscription(JointState, f'/{name}/joint_states',
                                     lambda msg, n=name: self.states.update({n: dict(zip(msg.name, msg.position))}),
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_subscription(Float64MultiArray, f'/{name}/forward_position_controller/commands',
                                     lambda msg, n=name: self.commands[n].append(list(msg.data)), 100)

    def on_status(self, msg):
        self.status = msg
        self.samples.append(msg)

    def on_tf(self, msg):
        self.frames.update({t.child_frame_id: t.header.frame_id for t in msg.transforms})

    def until(self, predicate, timeout=15):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() > deadline:
                raise AssertionError(f'Timed out; status={self.status}')
            rclpy.spin_once(self, timeout_sec=0.02)

    def service(self, kind, path, **fields):
        client = self.create_client(kind, path)
        try:
            assert client.wait_for_service(timeout_sec=10), path
            future = client.call_async(kind.Request(**fields))
            self.until(future.done)
            return future.result()
        finally:
            self.destroy_client(client)

    def project_service(self, path, value=None):
        response = self.service(Project, '/rgt_choreography/' + path,
                                json='' if value is None else json.dumps(value))
        assert response.success, response.error
        return parse_json(response.json)

    def transport(self, command, value=0.0):
        result = self.service(Transport, '/rgt_choreography/transport', command=command, value=float(value))
        assert result.success, result.error
        return result.status

    def assert_feedback(self, pose):
        self.until(lambda: len(self.states) == 2 and all(
            name in pose and abs(value - pose[name]) < 1e-7
            for state in self.states.values() for name, value in state.items()))


def example(metadata):
    p = new_project(metadata)
    first = p['keyframes'][0]
    p['keyframes'] = []
    # Small visible movements on both robots, followed by an exact hold.
    for t, offset, label, stop in [(0, 0, 'Ready', True), (0.7, 0.18, 'Exchange', False),
                                    (1.8, -0.12, 'Reply', True), (2.3, -0.12, 'Hold', True),
                                    (3, 0, 'Return', True)]:
        k = deepcopy(first)
        k.update(time=t, label=label, stop=stop)
        for robot in metadata['robots']:
            for i, joint in enumerate(robot['joints']):
                direction = 1 if robot['name'] == 'ur20' else -1
                q = joint['initial'] + offset * direction * (1 if i % 2 == 0 else 0.5)
                k['positions'][joint['name']] = min(joint['upper'], max(joint['lower'], q))
        p['keyframes'].append(k)
    return p


def editor_check(probe, directory):
    probe.until(lambda: probe.status is not None and probe.status.ready, timeout=45)
    metadata = probe.project_service('get_metadata')
    project = example(metadata)
    assert probe.project_service('load_project', project) == project
    # Save/reopen the exact versioned project.
    directory.mkdir(parents=True, exist_ok=True)
    project_path = directory / 'saber_exchange.project.json'
    project_path.write_text(json.dumps(project, indent=2) + '\n')
    probe.project_service('load_project', parse_json(project_path.read_text()))
    for bad in [dict(project, version=99), dict(project, keyframes=[]),
                dict(project, keyframes=[project['keyframes'][0]] * 2)]:
        response = probe.service(Project, '/rgt_choreography/load_project', json=json.dumps(bad))
        assert not response.success and response.error
        assert probe.project_service('get_project') == project
    # Topic and service previews are matched by name, independent of array order.
    draft = project['keyframes'][1]['positions']
    names = list(reversed(draft))
    msg = JointState(name=names, position=[draft[n] for n in names])
    result = probe.service(PreviewPose, '/rgt_choreography/preview_pose', pose=msg)
    assert result.success, result.error
    probe.assert_feedback(draft)
    publisher = probe.create_publisher(JointState, '/rgt_choreography/preview', 1)
    probe.until(lambda: publisher.get_subscription_count() > 0)
    draft2 = project['keyframes'][2]['positions']
    publisher.publish(JointState(name=names, position=[draft2[n] for n in names]))
    probe.assert_feedback(draft2)
    assert probe.project_service('get_project') == project
    probe.destroy_publisher(publisher)
    _, expected = compile_project(project, metadata)
    for t in [0, 0.3, 0.7, 1.5, 1.8, 2, 2.3, 3]:
        response = probe.transport('seek', t)
        pose = dict(zip(response.commanded.name, response.commanded.position))
        assert pose == Animation(expected).evaluate(t)
        probe.assert_feedback(pose)
    probe.transport('reset')
    probe.transport('speed', 0.7)
    probe.transport('play')
    probe.until(lambda: probe.status.playing and probe.status.playhead > 0.15)
    paused = probe.transport('pause')
    probe.until(lambda: not probe.status.playing)
    assert abs(probe.status.playhead - paused.playhead) < 1e-12
    # Deactivate only after the backend has positively verified mock hardware.
    probe.transport('play')
    probe.until(lambda: probe.status.playing)
    response = probe.service(SwitchController, '/nex10/controller_manager/switch_controller',
                             deactivate_controllers=['forward_position_controller'], strictness=2)
    assert response.ok
    try:
        probe.until(lambda: not probe.status.ready and not probe.status.playing)
        lost_at = probe.status.playhead
        response = probe.service(Transport, '/rgt_choreography/transport', command='play', value=0.0)
        assert not response.success
    finally:
        response = probe.service(SwitchController, '/nex10/controller_manager/switch_controller',
                                 activate_controllers=['forward_position_controller'], strictness=2)
        assert response.ok
    probe.until(lambda: probe.status.ready)
    assert not probe.status.playing and probe.status.playhead == lost_at
    probe.transport('speed', 3)
    probe.transport('play')
    probe.until(lambda: not probe.status.playing and probe.status.playhead == 3)
    probe.assert_feedback(project['keyframes'][-1]['positions'])
    for sample in probe.samples:
        if sample.playing:
            pose = Animation(expected).evaluate(sample.playhead)
            assert all(abs(pose[n] - q) < 1e-10 for n, q in zip(sample.commanded.name, sample.commanded.position))
    compiled = probe.project_service('export_animation')
    assert compiled == expected
    (directory / 'saber_exchange.playback.json').write_text(json.dumps(compiled, indent=2) + '\n')
    for tool, robot in metadata['scene']['attachments'].items():
        assert probe.frames[tool] == f'{robot}_tc_connector'
    print('PASS: edit/preview/seek/save/reopen/export; controller loss/reconnect; shared playback; saber TF')


def playback_check(probe, file):
    compiled = parse_json(file.read_text())
    animation = Animation(compiled)
    probe.until(lambda: probe.status is not None and probe.status.ready, timeout=45)
    probe.until(lambda: not probe.status.playing and probe.status.playhead == animation.duration, timeout=30)
    probe.assert_feedback(compiled['final_pose'])
    samples = [s for s in probe.samples if s.playing]
    # Start the probe before launching the player to capture the entire timeline.
    assert len(samples) >= 5, 'Start verification before the player or use a slower --speed'
    for sample in samples:
        pose = animation.evaluate(sample.playhead)
        assert all(abs(pose[n] - q) < 1e-10 for n, q in zip(sample.commanded.name, sample.commanded.position))
    for tool, robot in compiled['scene']['attachments'].items():
        assert probe.frames[tool] == f'{robot}_tc_connector'
    assert all(probe.commands.values())
    print(f'PASS: standalone playback ({len(samples)} status samples); exact compiled evaluator; feedback; saber TF')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output-dir', type=Path, default=Path('/tmp/rgt_choreography_integration'))
    parser.add_argument('--verify-playback', type=Path)
    args = parser.parse_args()
    rclpy.init()
    probe = Probe()
    try:
        if args.verify_playback:
            playback_check(probe, args.verify_playback)
        else:
            editor_check(probe, args.output_dir)
    finally:
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
