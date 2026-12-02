from copy import deepcopy
import pytest
from rgt_choreography.animation import new_project


@pytest.fixture
def metadata():
    return {'robots': [
        {'name': robot, 'joints': [{'name': f'{robot}_j{i}', 'lower': -7.0,
                                  'upper': 7.0, 'initial': 0.0} for i in range(6)]}
        for robot in ('ur20', 'nex10')],
        'scene': {'package': 'fixture', 'attachments': {'blue': 'nex10', 'red': 'ur20'}}}


@pytest.fixture
def project(metadata):
    result = new_project(metadata)
    first = result['keyframes'][0]
    result['keyframes'] = []
    for t, value in [(0, -1), (0.3, 0.5), (2.2, 1), (3, -0.5), (4, -0.5), (5, 0)]:
        key = deepcopy(first)
        key.update(time=t, stop=False, positions={name: value for name in first['positions']})
        result['keyframes'].append(key)
    return result
