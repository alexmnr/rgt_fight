"""Verify the example through the existing mock bringups. Run explicitly."""
from collections import defaultdict
import math
from pathlib import Path
import signal
import subprocess
import time

from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

from rgt_choreography.animation import parse_json

HOME = {'ur20': [0.001, -math.pi/2, math.pi/2, -math.pi/2, -math.pi/2, 0.001],
        'nex10': [0.0] * 6}
EXAMPLE = Path(__file__).resolve().parent.parent / 'examples/saber_exchange.playback.json'


def main():
    compiled = parse_json(EXAMPLE.read_text())
    samples = defaultdict(lambda: defaultdict(list))
    joints = {}
    frames = {}
    rclpy.init()
    node = Node('verify_trajectory_playback')

    def feedback(message, robot, axis):
        msg = message.feedback
        timestamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        samples[robot][bytes(message.goal_id.uuid)].append((timestamp, msg.actual.positions[msg.joint_names.index(axis)]))

    for robot in compiled['robots']:
        name, axis = robot['name'], robot['joints'][0]
        node.create_subscription(FollowJointTrajectory.Impl.FeedbackMessage,
            f'/{name}/joint_trajectory_controller/follow_joint_trajectory/_action/feedback',
            lambda msg, n=name, j=axis: feedback(msg, n, j), 20)
        node.create_subscription(JointState, f'/{name}/joint_states',
            lambda msg, n=name: joints.update({n: dict(zip(msg.name, msg.position))}), qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf', lambda msg: frames.update(
        (t.child_frame_id, t.header.frame_id) for t in msg.transforms), qos_profile_sensor_data)

    try:
        deadline = time.monotonic() + 8
        while len(joints) < 2 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert len(joints) == 2, 'Both mock bringups must be running'
        command = ['ros2', 'run', 'rgt_choreography', 'play', str(EXAMPLE), '--speed', '0.7']
        with subprocess.Popen(command) as player:
            try:
                deadline = time.monotonic() + 90
                while player.poll() is None and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
                assert player.poll() == 0, f'Playback failed or timed out ({player.returncode})'
            finally:
                if player.poll() is None:
                    player.send_signal(signal.SIGINT)
                    player.wait(timeout=8)
        peaks = {}
        for robot in compiled['robots']:
            name = robot['name']
            observed = max(samples[name].values(), key=len)
            assert len(observed) >= 20, f'{name}: insufficient trajectory feedback'
            direction = 1 if name == 'ur20' else -1
            peak = max(observed, key=lambda sample: direction * sample[1])
            assert abs(direction * peak[1] - 0.18) < 0.003, (name, peak)
            assert min(direction * value for _, value in observed) < -0.118, name
            peaks[name] = peak[0]
            actual = [joints[name][j] for j in robot['joints']]
            assert max(abs(a - b) for a, b in zip(actual, HOME[name])) < 0.005, (name, actual)
            print(f'{name}: {len(observed)} feedback samples, peak {peak[1]:.6f} rad, all six joints returned home')
        skew = abs(peaks['ur20'] - peaks['nex10'])
        assert skew < 0.06, f'Peak times differ by {skew:.3f}s'
        for tool, robot in compiled['scene']['attachments'].items():
            assert frames[tool] == f'{robot}_tc_connector', (tool, frames.get(tool))
        print(f'PASS: synchronized mock motion (peak skew {skew * 1000:.1f} ms), final home and saber TF')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
