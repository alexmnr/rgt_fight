"""Play compiled cubics through the two existing mock trajectory controllers."""
from functools import partial
import hashlib
import math
from pathlib import Path
import time
from uuid import uuid4
from xml.etree.ElementTree import ParseError

from action_msgs.msg import GoalStatus, GoalStatusArray
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.msg import ControllerManagerActivity
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration as RosDuration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from robot_manager_interfaces.srv import Home
from rgt_interfaces.srv import OverrideToolLocation
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from unique_identifier_msgs.msg import UUID

from .animation import number, parse_json, validate_playback
from .cell import robot_metadata, scene_metadata


ROBOTS = ('ur20', 'nex10')
CONTROLLER = 'joint_trajectory_controller'
CONTROLLER_TYPE = 'joint_trajectory_controller/JointTrajectoryController'
MOCK_PLUGIN = 'mock_components/GenericSystem'
ACTIVE_STATE = 3
ACTIVE_GOALS = {GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING}
NANOSECONDS = 1_000_000_000
START_LEAD_SECONDS = 1.0
POSITION_TOLERANCE = 0.005  # radians, for checking arrival from mock feedback


def waypoint(nanoseconds, positions, velocities):
    seconds, remainder = divmod(nanoseconds, NANOSECONDS)
    return JointTrajectoryPoint(positions=list(positions), velocities=list(velocities),
                                time_from_start=Duration(sec=seconds, nanosec=remainder))


def trajectory_points(compiled, joints, speed):
    """Convert cubics to position/velocity waypoints without fitting new tangents."""
    speed = number(speed, 'Speed')
    if speed <= 0:
        raise ValueError('Speed must be positive')
    segments = compiled['segments']
    if not segments:
        return []  # A static file is handled by the approach alone.
    points = [waypoint(0, (compiled['initial_pose'][j] for j in joints), [0.0] * len(joints))]
    previous_ns = 0
    for index, segment in enumerate(segments):
        seconds = segment['end'] / speed
        if not math.isfinite(seconds) or seconds >= 2**31:
            raise ValueError('Playback duration exceeds the ROS trajectory time range')
        end_ns = round(seconds * NANOSECONDS)
        if end_ns <= previous_ns or end_ns >= (2**31) * NANOSECONDS:
            raise ValueError('Playback speed puts waypoints outside the ROS time range or resolution')
        dt = segment['end'] - segment['start']
        next_segment = segments[index + 1] if index + 1 < len(segments) else None
        positions = []
        velocities = []
        for joint in joints:
            _, b, c, d = segment['coefficients'][joint]
            start_velocity = b / dt
            if index == 0 and not math.isclose(start_velocity, 0.0, abs_tol=1e-9):
                raise ValueError(f'{joint}: first waypoint must be at rest')
            end_velocity = math.fsum((b, 2*c, 3*d)) / dt
            if next_segment:
                coeff = next_segment['coefficients'][joint]
                outgoing = coeff[1] / (next_segment['end'] - next_segment['start'])
                if not math.isclose(end_velocity, outgoing, rel_tol=1e-8, abs_tol=1e-9):
                    raise ValueError(f'{joint}: velocity discontinuity at {segment["end"]} s')
                position, velocity = coeff[0], outgoing * speed
            else:
                if not math.isclose(end_velocity, 0.0, abs_tol=1e-9):
                    raise ValueError(f'{joint}: final waypoint must be at rest')
                position, velocity = compiled['final_pose'][joint], 0.0
            if not math.isfinite(velocity):
                raise ValueError(f'{joint}: speed produces a nonfinite joint velocity')
            positions.append(position)
            velocities.append(velocity)
        points.append(waypoint(end_ns, positions, velocities))
        previous_ns = end_ns
    return points


class TrajectoryPlayer(Node):
    def __init__(self):
        super().__init__('rgt_choreography')
        self.descriptions = {}
        self.feedback = {}
        self.activity = {}
        self.ready = {}
        self.statuses = {}
        self.tool_frames = {}
        self.scene_description = ''
        self.command_conflict = ''
        self.owned = {}
        self.actions = {}
        self.homes = {}
        self.hardware = {}
        self.controllers = {}
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/rgt/robot_description', self._scene, latched)
        self.create_subscription(TFMessage, '/tf', self._tf, qos_profile_sensor_data)
        self.override = self.create_client(OverrideToolLocation, '/rgt_manager/override_tool_location')
        for robot in ROBOTS:
            prefix = f'/{robot}'
            controller_path = f'{prefix}/{CONTROLLER}'
            action_path = f'{controller_path}/follow_joint_trajectory'
            self.actions[robot] = ActionClient(self, FollowJointTrajectory, action_path)
            self.homes[robot] = self.create_client(Home, f'{prefix}/home')
            self.hardware[robot] = self.create_client(
                ListHardwareComponents, f'{prefix}/controller_manager/list_hardware_components')
            self.controllers[robot] = self.create_client(
                ListControllers, f'{prefix}/controller_manager/list_controllers')
            self.create_subscription(String, f'{prefix}/robot_description',
                                     partial(self._description, robot), latched)
            self.create_subscription(JointState, f'{prefix}/joint_states',
                                     partial(self._joint_state, robot), qos_profile_sensor_data)
            self.create_subscription(ControllerManagerActivity, f'{prefix}/controller_manager/activity',
                                     partial(self._activity, robot), latched)
            self.create_subscription(Bool, f'{prefix}/ready', partial(self._ready, robot), latched)
            self.create_subscription(GoalStatusArray, f'{action_path}/_action/status',
                                     partial(self._goal_status, robot), latched)
            self.create_subscription(JointTrajectory, f'{controller_path}/joint_trajectory',
                                     partial(self._other_trajectory, robot), qos_profile_sensor_data)

    def _description(self, robot, message):
        self.descriptions[robot] = message.data

    def _joint_state(self, robot, message):
        self.feedback[robot] = dict(zip(message.name, message.position)), time.monotonic()

    def _activity(self, robot, message):
        self.activity[robot] = message

    def _ready(self, robot, message):
        self.ready[robot] = message.data

    def _goal_status(self, robot, message):
        self.statuses[robot] = message.status_list

    def _other_trajectory(self, robot, message):
        if self.owned:
            self.command_conflict = f'{robot}: another node published a trajectory during playback'

    def _scene(self, message):
        self.scene_description = hashlib.sha256(message.data.encode()).hexdigest()

    def _tf(self, message):
        for transform in message.transforms:
            self.tool_frames[transform.child_frame_id] = transform.header.frame_id, time.monotonic()

    def _wait(self, predicate, deadline, operation, check=None):
        while True:
            if check is not None:
                check()
            if predicate():
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise ValueError(f'Timed out waiting for {operation}')
            rclpy.spin_once(self, timeout_sec=min(0.05, remaining))

    def _call_services(self, clients, requests, timeout, description):
        futures = {name: client.call_async(requests[name]) for name, client in clients.items()}
        self._wait(lambda: all(f.done() for f in futures.values()),
                   time.monotonic() + timeout, description)
        return {name: future.result() for name, future in futures.items()}

    def _metadata(self):
        self._wait(lambda: all(r in self.descriptions for r in ROBOTS),
                   time.monotonic() + 30, 'both robot descriptions')
        robots = [robot_metadata(robot, self.descriptions[robot]) for robot in ROBOTS]
        scene = scene_metadata()
        return {'robots': robots, 'scene': scene}

    def _check_mock_controllers(self, joints):
        self._wait(lambda: all(client.service_is_ready() for client in
                               (*self.hardware.values(), *self.controllers.values())),
                   time.monotonic() + 30, 'both controller managers')
        hardware = self._call_services(self.hardware, {r: ListHardwareComponents.Request() for r in ROBOTS},
                                  5, 'hardware type checks')
        for robot, response in hardware.items():
            if not response.component or any(c.plugin_name != MOCK_PLUGIN for c in response.component):
                raise ValueError(f'{robot}: trajectory playback requires GenericSystem mock hardware')
            if any(c.state.id != ACTIVE_STATE for c in response.component):
                raise ValueError(f'{robot}: mock hardware is not active')
        controllers = self._call_services(self.controllers, {r: ListControllers.Request() for r in ROBOTS},
                                     5, 'trajectory controller checks')
        for robot, response in controllers.items():
            controller = next((c for c in response.controller if c.name == CONTROLLER), None)
            expected = {name + '/position' for name in joints[robot]}
            if (controller is None or controller.state != 'active' or controller.type != CONTROLLER_TYPE
                    or set(controller.claimed_interfaces) != expected):
                raise ValueError(f'{robot}: expected an active {CONTROLLER} claiming all six position interfaces')

    def _attached(self, attachments):
        for tool, robot in attachments.items():
            parent, seen = self.tool_frames.get(tool, ('', 0.0))
            if parent != f'{robot}_tc_connector' or time.monotonic() - seen > 1.0:
                return False
        return True

    def _attach(self, attachments):
        for tool, robot in attachments.items():
            response = self._call_services({'override': self.override},
                                      {'override': OverrideToolLocation.Request(tool=tool, location=robot)},
                                      5, f'attachment override for {tool}')['override']
            if not response.success:
                raise ValueError(f'RGT rejected attachment override for {tool} on {robot}')
            self.get_logger().info(f'Attached {tool} to {robot} in the mock scene')
        self._wait(lambda: self._attached(attachments), time.monotonic() + 5, 'both attachment transforms')

    def _home(self, phase):
        for robot in ROBOTS:
            if not self.ready.get(robot):
                raise ValueError(f'{robot}: manager is not ready for {phase} home')
        self.get_logger().info(f'Homing both robots ({phase})')
        results = self._call_services(self.homes, {robot: Home.Request() for robot in ROBOTS},
                                 90, f'{phase} home services')
        errors = [f'{robot}: {result.message or "Home failed"}'
                  for robot, result in results.items() if not result.success]
        if errors:
            raise ValueError(f'{phase} home failed ({"; ".join(errors)})')
        self._wait_idle()
        self.get_logger().info(f'Both robots homed ({phase})')

    def _fresh_pose(self, robot, joints):
        values, seen = self.feedback.get(robot, ({}, 0.0))
        if time.monotonic() - seen > 1.0:
            return None
        if not all(j in values and math.isfinite(values[j]) for j in joints):
            return None
        return {j: values[j] for j in joints}

    def _reached(self, joints, target):
        for robot, names in joints.items():
            pose = self._fresh_pose(robot, names)
            if pose is None or any(abs(pose[j] - target[j]) > POSITION_TOLERANCE for j in names):
                return False
        return True

    def _check_no_other_goals(self):
        if self.command_conflict:
            raise ValueError(self.command_conflict)
        for robot in ROBOTS:
            for status in self.statuses.get(robot, []):
                if (status.status in ACTIVE_GOALS
                        and bytes(status.goal_info.goal_id.uuid) != self.owned.get(robot)):
                    raise ValueError(f'{robot}: another trajectory goal is active')

    def _wait_idle(self, check=None):
        # Service/action completion and the final controller status arrive on
        # separate channels. Let queued status updates settle before handoff.
        idle_since = None

        def idle():
            nonlocal idle_since
            if any(s.status in ACTIVE_GOALS for statuses in self.statuses.values() for s in statuses):
                idle_since = None
                return False
            now = time.monotonic()
            if idle_since is None:
                idle_since = now
            return now - idle_since >= 0.15

        self._wait(idle, time.monotonic() + 3, 'both trajectory controllers to report idle', check)

    def _check_running(self, joints, attachments):
        self._check_no_other_goals()
        if not self._attached(attachments):
            raise ValueError('A tool attachment transform was lost during playback')
        for robot, names in joints.items():
            activity = self.activity.get(robot)
            active = activity and any(c.name == CONTROLLER and c.state.id == ACTIVE_STATE
                                      for c in activity.controllers)
            if (not active or not self.ready.get(robot) or not self.actions[robot].server_is_ready()
                    or self._fresh_pose(robot, names) is None):
                raise ValueError(f'{robot}: controller, robot readiness or joint feedback lost')

    def _cancel(self, handles, submissions):
        cancellations = {}
        failures = set()

        def request_cancels():
            for robot, future in submissions.items():
                if robot in handles or robot in failures or not future.done():
                    continue
                try:
                    handle = future.result()
                    if handle is None:
                        raise ValueError('No goal response')
                    handles[robot] = handle
                except Exception as exc:
                    failures.add(robot)
                    self.get_logger().warning(f'{robot}: could not determine goal acceptance: {exc}')
            for robot, handle in handles.items():
                if handle.accepted and robot not in cancellations and robot not in failures:
                    try:
                        cancellations[robot] = (handle.cancel_goal_async(), handle.get_result_async())
                    except Exception as exc:
                        failures.add(robot)
                        self.get_logger().warning(f'{robot}: could not request cancellation: {exc}')
            return (len(handles.keys() | failures) == len(submissions)
                    and all(cancel.done() and result.done() for cancel, result in cancellations.values()))

        try:
            self._wait(request_cancels, time.monotonic() + 5, 'trajectory cancellation')
            for robot, (_, result) in cancellations.items():
                if result.result().status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED,
                                                   GoalStatus.STATUS_SUCCEEDED):
                    self.get_logger().warning(f'{robot}: controller did not confirm a terminal goal state')
        except Exception as exc:
            self.get_logger().warning(f'Could not confirm both trajectories stopped: {exc}')

    def _send_pair(self, points, joints, target, attachments, phase):
        self._check_running(joints, attachments)
        stamp = (self.get_clock().now() + RosDuration(seconds=START_LEAD_SECONDS)).to_msg()
        submitted_at = time.monotonic()
        handles, submissions, results = {}, {}, {}
        self.owned = {name: uuid4().bytes for name in ROBOTS}
        self.get_logger().info(f'Sending synchronized trajectories ({phase})')
        try:
            for robot in ROBOTS:
                trajectory = JointTrajectory(joint_names=joints[robot], points=points[robot])
                trajectory.header.stamp = stamp
                goal = FollowJointTrajectory.Goal(trajectory=trajectory)
                goal.goal_time_tolerance = Duration(sec=2)
                submissions[robot] = self.actions[robot].send_goal_async(
                    goal, goal_uuid=UUID(uuid=list(self.owned[robot])))

            def accepted():
                for robot, future in submissions.items():
                    if robot not in handles and future.done():
                        handle = handles[robot] = future.result()
                        if not handle.accepted:
                            raise ValueError(f'{robot}: {phase} trajectory rejected')
                return len(handles) == len(ROBOTS)

            guard = partial(self._check_running, joints, attachments)
            self._wait(accepted, submitted_at + START_LEAD_SECONDS - 0.2,
                       f'both {phase} goals to be accepted before the start time', guard)
            results = {robot: handle.get_result_async() for robot, handle in handles.items()}

            def finished():
                for robot, future in results.items():
                    if future.done():
                        response = future.result()
                        if (response.status != GoalStatus.STATUS_SUCCEEDED
                                or response.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL):
                            detail = response.result.error_string or f'action status {response.status}'
                            raise ValueError(f'{robot}: {phase} failed: {detail}')
                return all(f.done() for f in results.values())

            end = points[ROBOTS[0]][-1].time_from_start
            duration = end.sec + end.nanosec / NANOSECONDS
            self._wait(finished, submitted_at + START_LEAD_SECONDS + duration + 10,
                       f'both {phase} trajectories to finish', guard)
            self._wait(lambda: self._reached(joints, target), time.monotonic() + 3,
                       f'joint feedback at the {phase} target', guard)
            self._wait_idle(guard)
        except BaseException:
            if submissions:
                self._cancel(handles, submissions)
            raise
        finally:
            self.owned.clear()

    def play(self, data, speed):
        metadata = self._metadata()
        compiled = validate_playback(data, metadata)
        joints = {r['name']: r['joints'] for r in compiled['robots']}
        points = {robot: trajectory_points(compiled, names, speed) for robot, names in joints.items()}
        attachments = metadata['scene']['attachments']

        def available():
            return (self.scene_description == metadata['scene']['urdf_sha256']
                    and self.override.service_is_ready()
                    and all(self.ready.get(r) and r in self.activity
                            and self.actions[r].server_is_ready() and self.homes[r].service_is_ready()
                            and self._fresh_pose(r, joints[r]) is not None for r in ROBOTS))

        self.get_logger().info('Waiting for both mock bringups and RGT Manager')
        self._wait(available, time.monotonic() + 45, 'robot managers, trajectory controllers and matching RGT scene')
        self._check_mock_controllers(joints)
        self._check_no_other_goals()
        self._attach(attachments)
        self._home('initial')
        initial = compiled['initial_pose']
        current = {r: self._fresh_pose(r, joints[r]) for r in ROBOTS}
        if any(pose is None for pose in current.values()):
            raise ValueError('Joint feedback unavailable after initial home')
        distance = max(abs(current[r][j] - initial[j]) for r in ROBOTS for j in joints[r])
        if distance > 1e-5:
            # A rest-to-rest cubic peaks at 1.5 times the average joint speed.
            approach_ns = round(max(1.0, 1.5 * distance / 0.5) * NANOSECONDS)
            approach = {r: [waypoint(0, (current[r][j] for j in joints[r]), [0.0] * 6),
                            waypoint(approach_ns, (initial[j] for j in joints[r]), [0.0] * 6)] for r in ROBOTS}
            self._send_pair(approach, joints, initial, attachments, 'approach to first pose')
        if points[ROBOTS[0]]:
            self._send_pair(points, joints, compiled['final_pose'], attachments, 'choreography')
        self._check_running(joints, attachments)
        self._home('final')
        self.get_logger().info('Trajectory playback complete')


def run_trajectory(file, speed, args=None):
    data = parse_json(Path(file).read_text())
    # Keep the ROS context alive on Ctrl+C long enough to cancel accepted goals.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = TrajectoryPlayer()
        node.play(data, speed)
    except ParseError as exc:
        raise ValueError(f'Invalid live robot description: {exc}') from exc
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
