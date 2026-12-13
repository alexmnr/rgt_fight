"""Send a compiled playback file to the running trajectory controllers."""
import argparse
from pathlib import Path
import runpy
import sys
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args
from trajectory_msgs.msg import JointTrajectory

from .animation import parse_json
from .trajectory_player import CONTROLLER, NANOSECONDS, ROBOTS, trajectory_points, waypoint


def wait_for(node, futures, timeout, on_response):
    pending = dict(futures)
    deadline = time.monotonic() + timeout if timeout is not None else None
    while pending:
        for robot, future in list(pending.items()):
            if future.done():
                on_response(robot, future.result())
                del pending[robot]
        if not pending:
            break
        remaining = 0.1 if deadline is None else deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError(f'Timed out waiting for {", ".join(pending)}')
        rclpy.spin_once(node, timeout_sec=min(0.1, remaining))


def play(node, playback, speed, before=None, after=None):
    trajectories = {}
    for robot in ROBOTS:
        joints = next(entry['joints'] for entry in playback['robots'] if entry['name'] == robot)
        points = trajectory_points(playback, joints, speed)
        if not points:
            # A static file becomes a single position target.
            points = [waypoint(NANOSECONDS, (playback['initial_pose'][j] for j in joints), [0.0] * len(joints))]
        trajectories[robot] = JointTrajectory(joint_names=joints, points=points)

    actions = {
        robot: ActionClient(node, FollowJointTrajectory, f'/{robot}/{CONTROLLER}/follow_joint_trajectory')
        for robot in ROBOTS
    }
    for robot, client in actions.items():
        if not client.wait_for_server(timeout_sec=10):
            raise RuntimeError(f'{robot}: trajectory action server unavailable')
    if before is not None:
        before(node, playback)

    submissions = {}
    handles = {}

    def accepted(robot, handle):
        handles[robot] = handle
        if not handle.accepted:
            raise RuntimeError(f'{robot}: trajectory goal rejected')

    def finished(robot, response):
        if (response.status != GoalStatus.STATUS_SUCCEEDED
                or response.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
            detail = response.result.error_string or f'action status {response.status}'
            raise RuntimeError(f'{robot}: {detail}')

    try:
        stamp = (node.get_clock().now() + Duration(seconds=1)).to_msg()
        for robot, trajectory in trajectories.items():
            trajectory.header.stamp = stamp
            submissions[robot] = actions[robot].send_goal_async(FollowJointTrajectory.Goal(trajectory=trajectory))
        wait_for(node, submissions, 0.8, accepted)
        results = {robot: handle.get_result_async() for robot, handle in handles.items()}
        wait_for(node, results, None, finished)
    except (Exception, KeyboardInterrupt):
        # An acceptance can arrive after the peer rejects its goal. Cancel both
        # accepted and newly acknowledged goals before destroying the clients.
        cancel_requests = {}

        def cancel(robot, handle):
            if handle.accepted:
                cancel_requests[robot] = handle.cancel_goal_async()

        try:
            for robot, handle in handles.items():
                cancel(robot, handle)
            pending = {robot: future for robot, future in submissions.items() if robot not in handles}
            try:
                wait_for(node, pending, 2, cancel)
            finally:
                wait_for(node, cancel_requests, 3, lambda *_: None)
        except Exception as exc:
            node.get_logger().warning(f'Could not confirm cancellation requests: {exc}')
        raise

    if after is not None:
        after(node, playback)


def main():
    parser = argparse.ArgumentParser(description='Send compiled playback directly to UR20 and NEX10')
    parser.add_argument('file', type=Path)
    parser.add_argument('--speed', type=float, default=1.0)
    parser.add_argument('--hooks', type=Path, help='Python file with optional before_playback and after_playback functions')
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    try:
        playback = parse_json(args.file.read_text())
        hooks = runpy.run_path(str(args.hooks)) if args.hooks else {}
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('rgt_choreography_simple_player')
        try:
            play(node, playback, args.speed, hooks.get('before_playback'), hooks.get('after_playback'))
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    except KeyboardInterrupt:
        parser.exit(130, 'Playback interrupted\n')
    except (ValueError, OSError, KeyError, StopIteration, RuntimeError) as exc:
        parser.exit(2, f'Playback error: {exc}\n')
