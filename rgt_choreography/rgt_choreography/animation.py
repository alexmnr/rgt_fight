"""Versioned file validation, PCHIP compilation and a shared pure evaluator.

Coefficients are [a,b,c,d] for a + b*u + c*u**2 + d*u**3, u in [0,1].
No angular wrapping or velocity/acceleration constraints are applied.
"""
from bisect import bisect_right
from copy import deepcopy
import json
import math

PROJECT = 'rgt-choreography-project'
PLAYBACK = 'rgt-choreography-playback'
VERSION = 1


def number(value, name):
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        raise ValueError(f'{name} must be a finite number')
    try:
        result = float(value)
    except OverflowError as exc:
        raise ValueError(f'{name} must be finite') from exc
    if not math.isfinite(result):
        raise ValueError(f'{name} must be finite')
    return result


def parse_json(text):
    def reject(value):
        raise ValueError(f'Nonfinite JSON value: {value}')

    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f'Duplicate JSON field: {key}')
            result[key] = value
        return result

    try:
        return json.loads(text, parse_constant=reject, object_pairs_hook=unique)
    except (json.JSONDecodeError, RecursionError) as exc:
        raise ValueError(f'Invalid JSON: {exc}') from exc


def identities(metadata):
    return [{'name': r['name'], 'joints': [j['name'] for j in r['joints']]}
            for r in metadata['robots']]


def joint_limits(metadata):
    return {j['name']: (j['lower'], j['upper'])
            for r in metadata['robots'] for j in r['joints']}


def validate_pose(pose, metadata):
    limits = joint_limits(metadata)
    if not isinstance(pose, dict) or set(pose) != set(limits):
        raise ValueError('Pose must contain exactly the twelve configured joint names')
    result = {}
    for name, (lower, upper) in limits.items():
        value = number(pose[name], name)
        if not lower <= value <= upper:
            raise ValueError(f'{name}: {value:.6g} rad outside [{lower:.6g}, {upper:.6g}]')
        result[name] = value
    return result


def header(data, kind, metadata):
    if not isinstance(data, dict) or data.get('format') != kind:
        raise ValueError(f'Expected {kind} file')
    if type(data.get('version')) is not int or data['version'] != VERSION:
        raise ValueError('Unsupported file version')
    if data.get('robots') != identities(metadata):
        raise ValueError('Robot/joint identities or ordering do not match this mock scene')
    if data.get('scene') != metadata['scene']:
        raise ValueError('Scene/attachment references do not match this mock scene')


def new_project(metadata):
    return {'format': PROJECT, 'version': VERSION, 'robots': identities(metadata),
            'scene': deepcopy(metadata['scene']), 'keyframes': [
                {'time': 0.0, 'label': 'Start', 'stop': True, 'positions': {
                    j['name']: j['initial'] for r in metadata['robots'] for j in r['joints']}}]}


def validate_project(data, metadata):
    header(data, PROJECT, metadata)
    keys = data.get('keyframes')
    if not isinstance(keys, list) or not keys:
        raise ValueError('Project needs at least one keyframe')
    result = deepcopy(data)
    previous = -1.0
    for index, key in enumerate(keys):
        if not isinstance(key, dict):
            raise ValueError('Keyframe must be an object')
        t = number(key.get('time'), 'Keyframe time')
        if t < 0 or t <= previous:
            raise ValueError('Keyframe times must be nonnegative, ordered and unique')
        if not isinstance(key.get('stop'), bool) or not isinstance(key.get('label', ''), str):
            raise ValueError('Keyframe stop must be boolean and label must be text')
        result['keyframes'][index] = {
            'time': t, 'label': key.get('label', ''), 'stop': key['stop'],
            'positions': validate_pose(key.get('positions'), metadata)}
        previous = t
    return result


def polynomial(c, u):
    a, b, cc, d = c
    return ((d * u + cc) * u + b) * u + a


def extrema(c):
    """All stationary points in the closed unit interval, with scaled roots."""
    _, b, cc, d = c
    scale = max(abs(b), abs(cc), abs(d))
    roots = [0.0, 1.0]
    if scale == 0:
        return roots
    aa, bb, c0 = 3 * (d / scale), 2 * (cc / scale), b / scale
    if aa == 0:
        if bb != 0:
            roots.append(-c0 / bb)
    else:
        disc = bb * bb - 4 * aa * c0
        if disc >= 0:
            q = -0.5 * (bb + math.copysign(math.sqrt(disc), bb))
            roots.append(q / aa)
            if q != 0:
                roots.append(c0 / q)
    return [u for u in roots if 0 <= u <= 1]


def check_curve(coefficients, limits):
    for name, c in coefficients.items():
        lower, upper = limits[name]
        for u in extrema(c):
            value = polynomial(c, u)
            if not math.isfinite(value) or value < lower - 1e-9 or value > upper + 1e-9:
                raise ValueError(f'Interpolated curve exceeds position limits for {name}')


def compile_project(data, metadata):
    project = validate_project(data, metadata)
    keys = project['keyframes']
    names = list(joint_limits(metadata))
    times = [k['time'] for k in keys]
    h = [b - a for a, b in zip(times, times[1:])]
    tangents = {name: [0.0] * len(keys) for name in names}
    for name in names:
        values = [k['positions'][name] for k in keys]
        slopes = [(b - a) / dt for a, b, dt in zip(values, values[1:], h)]
        for i in range(1, len(keys) - 1):
            left, right = slopes[i-1], slopes[i]
            if not keys[i]['stop'] and left != 0 and right != 0 and (left > 0) == (right > 0):
                # Scale interval weights to avoid overflowing for large timestamps.
                scale = max(h[i-1], h[i])
                w1 = 2 * (h[i] / scale) + h[i-1] / scale
                w2 = h[i] / scale + 2 * (h[i-1] / scale)
                small = min(abs(left), abs(right))
                tangent = (w1 + w2) * small / (
                    w1 * (small / abs(left)) + w2 * (small / abs(right)))
                tangents[name][i] = math.copysign(tangent, left)
    segments = []
    if times[0] > 0:
        segments.append({'start': 0.0, 'end': times[0], 'coefficients': {
            name: [keys[0]['positions'][name], 0.0, 0.0, 0.0] for name in names}})
    for i, dt in enumerate(h):
        coefficients = {}
        for name in names:
            a, z = keys[i]['positions'][name], keys[i+1]['positions'][name]
            b, end_slope = tangents[name][i] * dt, tangents[name][i+1] * dt
            coefficients[name] = [a, b, 3*(z-a) - 2*b - end_slope,
                                  2*(a-z) + b + end_slope]
        segments.append({'start': times[i], 'end': times[i+1], 'coefficients': coefficients})
    compiled = {'format': PLAYBACK, 'version': VERSION, 'robots': identities(metadata),
                'scene': deepcopy(project['scene']), 'duration': times[-1],
                'initial_pose': keys[0]['positions'], 'final_pose': keys[-1]['positions'],
                'segments': segments}
    return project, validate_playback(compiled, metadata)


def validate_playback(data, metadata):
    header(data, PLAYBACK, metadata)
    result = deepcopy(data)
    duration = number(data.get('duration'), 'Duration')
    if duration < 0:
        raise ValueError('Duration must be nonnegative')
    result['duration'] = duration
    initial = validate_pose(data.get('initial_pose'), metadata)
    final = validate_pose(data.get('final_pose'), metadata)
    result.update(initial_pose=initial, final_pose=final)
    segments = data.get('segments')
    if not isinstance(segments, list):
        raise ValueError('Segments must be an array')
    end = 0.0
    last = initial
    limits = joint_limits(metadata)
    for segment in segments:
        if not isinstance(segment, dict):
            raise ValueError('Segment must be an object')
        start = number(segment.get('start'), 'Segment start')
        stop = number(segment.get('end'), 'Segment end')
        if start != end or stop <= start:
            raise ValueError('Segments must be contiguous, ordered and have positive length')
        coefficients = segment.get('coefficients')
        if not isinstance(coefficients, dict) or set(coefficients) != set(limits):
            raise ValueError('Segment must contain every joint')
        for name, c in coefficients.items():
            if not isinstance(c, list) or len(c) != 4:
                raise ValueError('Each cubic must have four coefficients')
            for value in c:
                number(value, 'Coefficient')
            if not math.isclose(c[0], last[name], rel_tol=0, abs_tol=1e-9):
                raise ValueError('Discontinuous segment positions')
        check_curve(coefficients, limits)
        last = {name: polynomial(c, 1.0) for name, c in coefficients.items()}
        end = stop
    if end != duration or any(not math.isclose(last[n], final[n], rel_tol=0, abs_tol=1e-9)
                              for n in limits):
        raise ValueError('Duration/final pose does not match compiled segments')
    return result


class Animation:
    def __init__(self, compiled):
        self.data = deepcopy(compiled)
        self.duration = compiled['duration']
        self.starts = [s['start'] for s in compiled['segments']]

    def evaluate(self, t):
        if t <= 0:
            return dict(self.data['initial_pose'])
        if t >= self.duration:
            return dict(self.data['final_pose'])
        segment = self.data['segments'][bisect_right(self.starts, t) - 1]
        u = (t - segment['start']) / (segment['end'] - segment['start'])
        return {name: polynomial(c, u) for name, c in segment['coefficients'].items()}
