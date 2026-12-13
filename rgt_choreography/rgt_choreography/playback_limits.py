"""Check a compiled playback's continuous velocity and acceleration offline."""
import argparse
from dataclasses import dataclass
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml

from .animation import PLAYBACK, VERSION, number, parse_json, polynomial


LIMIT_PACKAGES = {'ur20': 'ur_bringup', 'nex10': 'ynx_bringup'}


@dataclass(frozen=True)
class Violation:
    joint: str
    quantity: str
    peak: float
    limit: float
    file_time: float
    segment: int


def load_limits():
    limits = {}
    for robot, package in LIMIT_PACKAGES.items():
        path = Path(get_package_share_directory(package)) / 'config/joint_limits.yaml'
        settings = yaml.safe_load(path.read_text())['joint_limits']
        if not isinstance(settings, dict) or len(settings) != 6:
            raise ValueError(f'{path}: expected six joint limit entries')
        limits[robot] = {}
        for name, config in settings.items():
            if not isinstance(config, dict):
                raise ValueError(f'{path}: invalid limits for {name}')
            bounds = []
            for quantity in ('velocity', 'acceleration'):
                if config.get(f'has_{quantity}_limits') is not True:
                    raise ValueError(f'{path}: {name} has no enabled {quantity} limit')
                limit = number(config.get(f'max_{quantity}'), f'{name} {quantity} limit')
                if limit <= 0:
                    raise ValueError(f'{path}: {name} {quantity} limit must be positive')
                bounds.append(limit)
            limits[robot][f'{robot}_{name}'] = tuple(bounds)
    return limits


def _file_joint_limits(data, limits_by_robot):
    if not isinstance(data, dict) or data.get('format') != PLAYBACK:
        raise ValueError(f'Expected {PLAYBACK} JSON')
    if type(data.get('version')) is not int or data['version'] != VERSION:
        raise ValueError('Unsupported playback file version')
    robots = data.get('robots')
    if not isinstance(robots, list) or len(robots) != len(limits_by_robot):
        raise ValueError('Playback must specify both robots')
    seen = set()
    joint_limits = {}
    for entry in robots:
        robot = entry['name']
        joints = entry['joints']
        configured = limits_by_robot.get(robot)
        if (configured is None or robot in seen or not isinstance(joints, list)
                or len(joints) != len(configured) or set(joints) != configured.keys()):
            raise ValueError(f'{robot}: playback joint names do not match configured limits')
        seen.add(robot)
        joint_limits.update((joint, configured[joint]) for joint in joints)
    return joint_limits


def _pose(data, key, joints):
    pose = data.get(key)
    if not isinstance(pose, dict) or pose.keys() != joints.keys():
        raise ValueError(f'{key} must include every configured joint')
    return {joint: number(value, f'{key} {joint}') for joint, value in pose.items()}


def _peaks(b, c, d, inverse_duration):
    # q'(u) is quadratic. Its largest magnitude is at an endpoint or where
    # q''(u) vanishes. q''(u) is linear, so its endpoints suffice.
    velocity_at = [0.0, 1.0]
    if d != 0.0:
        turning_point = (-c / d) / 3.0
        if 0.0 < turning_point < 1.0:
            velocity_at.append(turning_point)
    velocity = [(abs(math.fsum((b, 2*c*u, 3*d*u*u))) * inverse_duration, u) for u in velocity_at]
    acceleration = [(abs(math.fsum((2*c, 6*d*u))) * inverse_duration * inverse_duration, u)
                    for u in (0.0, 1.0)]
    return max(velocity), max(acceleration)


def check_playback(data, limits_by_robot, speed=1.0):
    """Return the worst violation per joint and quantity, using file-time locations."""
    speed = number(speed, 'Speed')
    if speed <= 0:
        raise ValueError('Speed must be positive')
    joints = _file_joint_limits(data, limits_by_robot)
    last_position = _pose(data, 'initial_pose', joints)
    final_position = _pose(data, 'final_pose', joints)
    last_velocity = dict.fromkeys(joints, 0.0)
    segments = data.get('segments')
    if not isinstance(segments, list):
        raise ValueError('Playback segments must be an array')

    worst = {}
    end = 0.0
    for index, segment in enumerate(segments, start=1):
        start = number(segment['start'], 'Segment start')
        stop = number(segment['end'], 'Segment end')
        if start != end or stop <= start:
            raise ValueError(f'Segment {index}: expected contiguous times and positive duration')
        end = stop
        coefficients = segment['coefficients']
        if not isinstance(coefficients, dict) or coefficients.keys() != joints.keys():
            raise ValueError(f'Segment {index}: coefficients must include every configured joint')
        duration = stop - start
        for joint, values in coefficients.items():
            if not isinstance(values, list) or len(values) != 4:
                raise ValueError(f'Segment {index}, {joint}: expected four cubic coefficients')
            a, b, c, d = coeff = [number(value, f'{joint} coefficient') for value in values]
            if not math.isclose(a, last_position[joint], rel_tol=0, abs_tol=1e-9):
                raise ValueError(f'{joint}: discontinuous position at {start:.9g} s')
            if not math.isclose(b / duration, last_velocity[joint], rel_tol=1e-8, abs_tol=1e-9):
                raise ValueError(f'{joint}: velocity jumps at {start:.9g} s, so acceleration is undefined')
            last_position[joint] = polynomial(coeff, 1.0)
            last_velocity[joint] = math.fsum((b, 2*c, 3*d)) / duration
            for quantity, (peak, u), limit in zip(
                    ('velocity', 'acceleration'), _peaks(b, c, d, speed / duration), joints[joint]):
                if not math.isfinite(peak):
                    raise ValueError(f'{joint}: nonfinite {quantity} in segment {index}')
                key = joint, quantity
                if peak > limit and (key not in worst or peak > worst[key].peak):
                    worst[key] = Violation(joint, quantity, peak, limit, start + u * duration, index)

    if end != number(data.get('duration'), 'Playback duration'):
        raise ValueError('Playback duration does not match the last segment')
    for joint in joints:
        if not math.isclose(last_position[joint], final_position[joint], rel_tol=0, abs_tol=1e-9):
            raise ValueError(f'{joint}: discontinuous final position at {end:.9g} s')
        if not math.isclose(last_velocity[joint], 0.0, abs_tol=1e-9):
            raise ValueError(f'{joint}: velocity jumps at the final hold, so acceleration is undefined')
    return list(worst.values())


def main():
    parser = argparse.ArgumentParser(description='Check compiled playback against UR20 and NEX10 joint limits')
    parser.add_argument('file', type=Path)
    parser.add_argument('--speed', type=float, default=1.0, help='use the same speed factor as playback')
    args = parser.parse_args()
    try:
        limits = load_limits()
        violations = check_playback(parse_json(args.file.read_text()), limits, args.speed)
    except (ValueError, TypeError, OSError, LookupError, ArithmeticError, yaml.YAMLError) as exc:
        parser.exit(2, f'Could not check playback: {exc}\n')

    if not violations:
        print(f'PASS: all 12 joints within configured velocity and acceleration limits at {args.speed:g}x')
        return 0
    print(f'FAIL: {len(violations)} joint limits exceeded at {args.speed:g}x (worst per joint and quantity)')
    for violation in violations:
        unit = 'rad/s' if violation.quantity == 'velocity' else 'rad/s²'
        print(f'  {violation.joint} {violation.quantity}: {violation.peak:.9g} > {violation.limit:.9g} {unit}'
              f' at file time {violation.file_time:.6g} s (segment {violation.segment})')
    return 1
