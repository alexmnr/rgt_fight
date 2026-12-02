"""ROS adapter for the mock forwarding controllers and player CLI."""
import argparse
from contextlib import contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import sys
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.utilities import remove_ros_args
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from tf2_msgs.msg import TFMessage
from rgt_interfaces.srv import OverrideToolLocation
from rgt_choreography_interfaces.msg import Status
from rgt_choreography_interfaces.srv import Project, Transport as TransportService, PreviewPose

from .animation import (Animation, compile_project, new_project, parse_json,
                        validate_playback, validate_pose)
from .cell import generate_cell
from .transport import Transport


@contextmanager
def command_producer_lock():
    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    with open(f'/tmp/rgt_choreography_{domain}.lock', 'a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('Another choreography command producer is already running') from exc
        yield


class ChoreographyNode(Node):
    def __init__(self, playback_file=None, speed=1.0):
        super().__init__('rgt_choreography')
        _, self.metadata = generate_cell()
        self.project, compiled = compile_project(new_project(self.metadata), self.metadata)
        self.standalone = playback_file is not None
        if self.standalone:
            compiled = validate_playback(parse_json(Path(playback_file).read_text()), self.metadata)
        self.transport = Transport(Animation(compiled), time.monotonic())
        self.transport.command('speed', speed, time.monotonic())
        self.revision = 0
        self._autostart = self.standalone
        self._last_error = ''
        self._preview_error = ''
        self._description_seen = 0.0
        self._tool_frames = {}
        self._override_pending = {}
        self._override_last = {}
        self._health = {}
        self._pending = {}
        self._feedback_seen = {}
        self.outputs = {}
        self.health_clients = {}
        self._cell_subscriptions = []
        self._editor_services = []
        for robot in self.metadata['robots']:
            name = robot['name']
            self.outputs[name] = self.create_publisher(
                Float64MultiArray, f'/{name}/forward_position_controller/commands', 1)
            for kind, service in [('controllers', ListControllers), ('hardware', ListHardwareComponents)]:
                path = 'list_controllers' if kind == 'controllers' else 'list_hardware_components'
                self.health_clients[(name, kind)] = self.create_client(
                    service, f'/{name}/controller_manager/{path}')
            self._cell_subscriptions.append(self.create_subscription(
                JointState, f'/{name}/joint_states',
                lambda msg, r=robot: self._feedback(msg, r),
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)))
        self.override = self.create_client(OverrideToolLocation, '/rgt_manager/override_tool_location')
        self._cell_subscriptions.append(self.create_subscription(TFMessage, '/tf', self._tf, 10))
        self._cell_subscriptions.append(self.create_subscription(
            String, '/rgt/robot_description', self._scene_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
        self.status_publisher = self.create_publisher(Status, '/rgt_choreography/status', 1)
        if not self.standalone:
            for path, callback in [
                    ('get_metadata', self._metadata), ('get_project', self._get_project),
                    ('load_project', self._load), ('export_animation', self._export)]:
                self._editor_services.append(self.create_service(Project, f'/rgt_choreography/{path}', callback))
            self._editor_services.append(self.create_service(
                TransportService, '/rgt_choreography/transport', self._transport))
            self._editor_services.append(self.create_service(
                PreviewPose, '/rgt_choreography/preview_pose', self._preview_service))
            self._cell_subscriptions.append(self.create_subscription(
                JointState, '/rgt_choreography/preview', self._preview_topic, 1))
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.004, self._tick, clock=steady)
        self.create_timer(0.05, self._status, clock=steady)
        self.create_timer(0.25, self._poll, clock=steady)
        self.get_logger().info('Waiting for both mock controllers and saber transforms')

    def _feedback(self, msg, robot):
        expected = {j['name'] for j in robot['joints']}
        values = dict(zip(msg.name, msg.position))
        if expected <= values.keys():
            self._feedback_seen[robot['name']] = time.monotonic()

    def _scene_description(self, msg):
        if hashlib.sha256(msg.data.encode()).hexdigest() == self.metadata['scene']['urdf_sha256']:
            self._description_seen = time.monotonic()

    def _tf(self, msg):
        for transform in msg.transforms:
            if transform.child_frame_id in self.metadata['scene']['attachments']:
                self._tool_frames[transform.child_frame_id] = (
                    transform.header.frame_id, time.monotonic())

    def _health_result(self, future, key):
        try:
            response = future.result()
            name, kind = key
            robot = next(r for r in self.metadata['robots'] if r['name'] == name)
            expected = {j['name'] + '/position' for j in robot['joints']}
            if kind == 'controllers':
                controllers = {c.name: c for c in response.controller}
                forwarding = controllers.get('forward_position_controller')
                broadcaster = controllers.get('joint_state_broadcaster')
                valid = (forwarding is not None and forwarding.state == 'active'
                         and forwarding.type == 'forward_command_controller/ForwardCommandController'
                         and set(forwarding.claimed_interfaces) == expected
                         and broadcaster is not None and broadcaster.state == 'active')
            else:
                valid = bool(response.component) and all(
                    c.plugin_name == 'mock_components/GenericSystem' and c.state.id == 3
                    for c in response.component)
            self._health[key] = (bool(valid), time.monotonic())
        except Exception as exc:
            self.get_logger().warning(f'Controller check failed: {exc}')
            self._health[key] = (False, time.monotonic())
        finally:
            self._pending.pop(key, None)

    def _poll(self):
        now = time.monotonic()
        for key, client in self.health_clients.items():
            pending = self._pending.get(key)
            if pending and now - pending[1] > 1.0:
                client.remove_pending_request(pending[0])
                pending[0].cancel()
                self._pending.pop(key, None)
            if key not in self._pending and client.service_is_ready():
                request = ListControllers.Request() if key[1] == 'controllers' else ListHardwareComponents.Request()
                future = client.call_async(request)
                self._pending[key] = (future, now)
                future.add_done_callback(lambda f, k=key: self._health_result(f, k))
        for tool, robot in self.metadata['scene']['attachments'].items():
            parent, seen = self._tool_frames.get(tool, ('', 0.0))
            pending = self._override_pending.get(tool)
            if pending and now - pending[1] > 2:
                self.override.remove_pending_request(pending[0])
                pending[0].cancel()
                self._override_pending.pop(tool, None)
            if parent == f'{robot}_tc_connector' and now - seen < 1.0:
                continue
            if (tool not in self._override_pending and self.override.service_is_ready()
                    and now - self._override_last.get(tool, 0) > 1):
                request = OverrideToolLocation.Request(tool=tool, location=robot)
                future = self.override.call_async(request)
                self._override_pending[tool] = (future, now)
                self._override_last[tool] = now
                future.add_done_callback(lambda f, t=tool: self._attachment_result(f, t))

    def _attachment_result(self, future, tool):
        try:
            if not future.result().success:
                self.get_logger().error(f'Scene rejected attachment for {tool}')
        except Exception as exc:
            self.get_logger().warning(f'Attachment request failed: {exc}')
        finally:
            self._override_pending.pop(tool, None)

    def _readiness(self, now):
        for robot in self.metadata['robots']:
            name = robot['name']
            for kind in ('controllers', 'hardware'):
                valid, checked = self._health.get((name, kind), (False, 0))
                if not valid or now - checked > 1.0:
                    return False, f'{name}: waiting for active mock {kind}'
            if now - self._feedback_seen.get(name, 0) > 1.0:
                return False, f'{name}: joint-state feedback unavailable'
            if self.outputs[name].get_subscription_count() < 1:
                return False, f'{name}: position controller is not subscribed'
            if self.count_publishers(f'/{name}/forward_position_controller/commands') > 1:
                return False, f'{name}: another command publisher is present'
        if not self._description_seen or not self.override.service_is_ready():
            return False, 'Waiting for RGT scene publication/service'
        for tool, robot in self.metadata['scene']['attachments'].items():
            parent, seen = self._tool_frames.get(tool, ('', 0))
            if parent != f'{robot}_tc_connector' or now - seen > 1.0:
                return False, f'Waiting for {tool} on {robot}'
        return True, ''

    def _tick(self):
        now = time.monotonic()
        ready, error = self._readiness(now)
        # Freeze at the last published pose if output disappears; never advance
        # to a pose that one side did not receive.
        if not ready:
            self.transport.playing = False
        self.transport.readiness(ready, error, now)
        if error != self._last_error:
            if error:
                self.get_logger().warning(error)
            else:
                self.get_logger().info('Mock cell ready')
            self._last_error = error
        if self._autostart and ready:
            self.transport.command('play', 0, now)
            self._autostart = False
        pose = self.transport.tick(now)
        if ready:
            self._publish(pose)

    def _publish(self, pose):
        for robot in self.metadata['robots']:
            self.outputs[robot['name']].publish(Float64MultiArray(
                data=[pose[j['name']] for j in robot['joints']]))

    def _status(self):
        self.status_publisher.publish(self._make_status())

    def _make_status(self):
        t = self.transport
        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.name = list(t.pose)
        joint_state.position = list(t.pose.values())
        return Status(
            ready=t.ready, playing=t.playing, playhead=t.playhead,
            duration=float(t.animation.duration), speed=t.speed,
            error=t.error or self._preview_error, commanded=joint_state, revision=self.revision)

    def _reply(self, response, action):
        try:
            value = action()
            response.success = True
            response.error = ''
            if hasattr(response, 'json'):
                response.json = json.dumps(value, allow_nan=False)
            self._preview_error = ''
        except (ValueError, TypeError, KeyError, OverflowError) as exc:
            response.success, response.error = False, str(exc)
        return response

    def _metadata(self, request, response):
        return self._reply(response, lambda: self.metadata)

    def _get_project(self, request, response):
        return self._reply(response, lambda: self.project)

    def _load(self, request, response):
        def load():
            project, compiled = compile_project(parse_json(request.json), self.metadata)
            # Commit only after all validation/compilation succeeds.
            self.project = project
            self.transport.replace(Animation(compiled), time.monotonic())
            self.revision += 1
            return self.project
        return self._reply(response, load)

    def _export(self, request, response):
        return self._reply(response, lambda: self.transport.animation.data)

    def _transport(self, request, response):
        def command():
            ready, error = self._readiness(time.monotonic())
            self.transport.readiness(ready, error, time.monotonic())
            self.transport.command(request.command, request.value, time.monotonic())
        result = self._reply(response, command)
        result.status = self._make_status()
        return result

    def _preview(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            raise ValueError('Preview needs unique names and one position per joint')
        pose = validate_pose(dict(zip(msg.name, msg.position)), self.metadata)
        self.transport.preview(pose, time.monotonic())
        self._preview_error = ''

    def _preview_topic(self, msg):
        try:
            self._preview(msg)
        except (ValueError, TypeError) as exc:
            self._preview_error = str(exc)

    def _preview_service(self, request, response):
        return self._reply(response, lambda: self._preview(request.pose))

def run(playback_file=None, speed=1.0, args=None):
    rclpy.init(args=args)
    node = None
    try:
        with command_producer_lock():
            node = ChoreographyNode(playback_file, speed)
            try:
                rclpy.spin(node)
            finally:
                node.destroy_node()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def main(args=None):
    run(args=args)


def play_main(args=None):
    parser = argparse.ArgumentParser(description='Play compiled JSON into the running mock cell')
    parser.add_argument('file')
    parser.add_argument('--speed', type=float, default=1.0)
    parser.add_argument('--mode', choices=['forward', 'trajectory'], default='forward',
                        help='forward for mock_scene.launch.py; trajectory for existing mock bringups')
    parsed = parser.parse_args(remove_ros_args(args=sys.argv if args is None else args)[1:])
    try:
        if parsed.mode == 'trajectory':
            from .trajectory_player import run_trajectory
            with command_producer_lock():
                run_trajectory(parsed.file, parsed.speed, args=args)
        else:
            run(parsed.file, parsed.speed, args=args)
    except KeyboardInterrupt:
        parser.exit(130, 'Playback interrupted\n')
    except (ValueError, OSError) as exc:
        parser.exit(2, f'Playback error: {exc}\n')
