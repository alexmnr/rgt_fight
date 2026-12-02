from copy import deepcopy
import json
import math
import pytest
from rgt_choreography.animation import (
    Animation, compile_project, parse_json, validate_playback, new_project,
)


def test_exact_keys_and_bounded_irregular_interpolation(metadata, project):
    _, compiled = compile_project(project, metadata)
    animation = Animation(compiled)
    for key in project['keyframes']:
        assert animation.evaluate(key['time']) == pytest.approx(key['positions'])
    for left, right in zip(project['keyframes'], project['keyframes'][1:]):
        for i in range(101):
            t = left['time'] + (right['time'] - left['time']) * i / 100
            for name, q in animation.evaluate(t).items():
                assert min(left['positions'][name], right['positions'][name]) - 1e-10 <= q
                assert q <= max(left['positions'][name], right['positions'][name]) + 1e-10


def test_zero_endpoint_and_stop_velocities(metadata, project):
    project['keyframes'][1]['stop'] = True
    _, c = compile_project(project, metadata)
    first, second = c['segments'][:2]
    final = c['segments'][-1]
    for name in c['initial_pose']:
        assert first['coefficients'][name][1] == 0
        a, b, cc, d = first['coefficients'][name]
        assert b + 2*cc + 3*d == pytest.approx(0, abs=1e-12)
        assert second['coefficients'][name][1] == 0
        a, b, cc, d = final['coefficients'][name]
        assert b + 2*cc + 3*d == pytest.approx(0, abs=1e-12)


def test_hold_is_exact(metadata, project):
    _, c = compile_project(project, metadata)
    a = Animation(c)
    for t in (3, 3.1, 3.5, 3.9, 4):
        assert a.evaluate(t) == project['keyframes'][3]['positions']


def test_rotations_do_not_wrap(metadata, project):
    project['keyframes'] = project['keyframes'][:2]
    for k, value in zip(project['keyframes'], (math.radians(-350), math.radians(350))):
        k['positions'] = {n: value for n in k['positions']}
    _, c = compile_project(project, metadata)
    assert list(Animation(c).evaluate(0.15).values()) == pytest.approx([0] * 12, abs=1e-12)
    assert list(Animation(c).evaluate(0.3).values())[0] > 6


def test_single_key_and_leading_hold(metadata):
    p = new_project(metadata)
    _, c = compile_project(p, metadata)
    assert c['segments'] == [] and c['duration'] == 0
    assert Animation(c).evaluate(100) == p['keyframes'][0]['positions']
    p['keyframes'][0]['time'] = 3
    _, c = compile_project(p, metadata)
    assert Animation(c).evaluate(1) == p['keyframes'][0]['positions']


def test_export_roundtrip_exact(metadata, project):
    _, c = compile_project(project, metadata)
    loaded = validate_playback(parse_json(json.dumps(c)), metadata)
    for i in range(501):
        assert Animation(c).evaluate(i / 100) == Animation(loaded).evaluate(i / 100)


@pytest.mark.parametrize('mutate', [
    lambda p: p.update(version=2),
    lambda p: p.update(version=True),
    lambda p: p['robots'].reverse(),
    lambda p: p['scene'].update(attachments={}),
    lambda p: p.update(keyframes=[]),
    lambda p: p['keyframes'][1].update(time=0),
    lambda p: p['keyframes'][1].update(time=-1),
    lambda p: p['keyframes'][1].update(time=float('nan')),
    lambda p: p['keyframes'][1].update(stop=1),
    lambda p: p['keyframes'][1].update(positions={}),
    lambda p: p['keyframes'][1]['positions'].update(ur20_j0=8),
    lambda p: p['keyframes'][1]['positions'].update(ur20_j0=float('inf')),
])
def test_invalid_project(metadata, project, mutate):
    mutate(project)
    with pytest.raises(ValueError):
        compile_project(project, metadata)


@pytest.mark.parametrize('text', ['{"version":1,"version":2}', '{"x":NaN}', '{', 'null'])
def test_malformed_json(metadata, text):
    with pytest.raises(ValueError):
        compile_project(parse_json(text), metadata)


def test_compiled_interior_extremum_rejected(metadata):
    p = new_project(metadata)
    _, c = compile_project(p, metadata)
    c['duration'] = 1
    # Endpoints are zero; the internal maximum is 8 rad (limit is 7).
    c['segments'] = [{'start': 0, 'end': 1, 'coefficients': {
        name: [0, 32, -32, 0] for name in c['initial_pose']}}]
    with pytest.raises(ValueError, match='Interpolated curve'):
        validate_playback(c, metadata)


@pytest.mark.parametrize('mutation', ['gap', 'nonfinite', 'discontinuity', 'duration', 'final'])
def test_invalid_compiled(metadata, project, mutation):
    _, c = compile_project(project, metadata)
    if mutation == 'gap':
        c['segments'][1]['start'] += 0.01
    elif mutation == 'nonfinite':
        c['segments'][0]['coefficients']['ur20_j0'][1] = float('inf')
    elif mutation == 'discontinuity':
        c['segments'][1]['coefficients']['ur20_j0'][0] += 0.1
    elif mutation == 'duration':
        c['duration'] += 1
    else:
        c['final_pose']['ur20_j0'] += 0.1
    with pytest.raises(ValueError):
        validate_playback(c, metadata)
