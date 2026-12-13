from copy import deepcopy

import pytest

from rgt_choreography.animation import compile_project, new_project
from rgt_choreography.playback_limits import check_playback


@pytest.fixture
def bounds(metadata):
    return {robot['name']: {j['name']: (2.0, 8.0) for j in robot['joints']}
            for robot in metadata['robots']}


def test_interior_velocity_peak_and_acceleration_endpoints(metadata, bounds):
    project = new_project(metadata)
    last = deepcopy(project['keyframes'][0])
    last['time'] = 1.0
    last['positions']['ur20_j0'] = -1.0
    project['keyframes'].append(last)
    _, compiled = compile_project(project, metadata)

    assert check_playback(compiled, bounds) == []
    speedup = check_playback(compiled, bounds, speed=2.0)
    assert [(v.joint, v.quantity, v.peak) for v in speedup] == [
        ('ur20_j0', 'velocity', 3.0), ('ur20_j0', 'acceleration', 24.0)]
    assert speedup[0].file_time == 0.5
    assert speedup[1].file_time in (0, 1)


def test_checks_acceleration_on_both_sides_of_a_join(metadata, bounds):
    project = new_project(metadata)
    for t, position in [(1.0, 0.0), (1.25, 0.25)]:
        key = deepcopy(project['keyframes'][0])
        key['time'] = t
        key['positions']['nex10_j0'] = position
        project['keyframes'].append(key)
    _, compiled = compile_project(project, metadata)
    violation, = check_playback(compiled, bounds)
    assert (violation.joint, violation.quantity, violation.peak) == ('nex10_j0', 'acceleration', 24.0)
    assert violation.segment == 2


def test_rejects_velocity_jump_even_below_velocity_limit(metadata, project, bounds):
    _, compiled = compile_project(project, metadata)
    coefficients = compiled['segments'][1]['coefficients']['ur20_j0']
    coefficients[1] += 0.01
    coefficients[2] -= 0.01  # Keep the segment's endpoint position unchanged.
    with pytest.raises(ValueError, match='acceleration is undefined'):
        check_playback(compiled, bounds)


def test_static_and_unknown_joint(metadata, bounds):
    _, compiled = compile_project(new_project(metadata), metadata)
    assert check_playback(compiled, bounds) == []
    compiled['robots'][0]['joints'][0] = 'unknown'
    with pytest.raises(ValueError, match='joint names'):
        check_playback(compiled, bounds)
