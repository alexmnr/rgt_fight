import pytest

from rgt_choreography.animation import Animation, compile_project, new_project
from rgt_choreography.trajectory_player import trajectory_points


def seconds(point):
    stamp = point.time_from_start
    return stamp.sec + stamp.nanosec * 1e-9


def test_waypoints_reconstruct_compiled_curve_at_changed_speed(metadata, project):
    _, compiled = compile_project(project, metadata)
    animation = Animation(compiled)
    speed = 2.0
    for robot in compiled['robots']:
        joints = robot['joints']
        points = trajectory_points(compiled, joints, speed)
        assert list(points[0].velocities) == list(points[-1].velocities) == [0.0] * 6
        assert any(abs(v) > 0 for v in points[1].velocities)
        for left, right in zip(points, points[1:]):
            duration = seconds(right) - seconds(left)
            for fraction in (0, 0.2, 0.5, 0.8, 1):
                u2, u3 = fraction**2, fraction**3
                expected = animation.evaluate((seconds(left) + fraction * duration) * speed)
                for i, joint in enumerate(joints):
                    position = ((2*u3 - 3*u2 + 1) * left.positions[i]
                                + (u3 - 2*u2 + fraction) * duration * left.velocities[i]
                                + (-2*u3 + 3*u2) * right.positions[i]
                                + (u3 - u2) * duration * right.velocities[i])
                    assert position == pytest.approx(expected[joint], abs=1e-10)


def test_wrong_tangent_at_join_is_rejected(metadata, project):
    _, compiled = compile_project(project, metadata)
    joints = compiled['robots'][0]['joints']
    coefficients = compiled['segments'][1]['coefficients'][joints[0]]
    coefficients[1] += 0.1
    coefficients[2] -= 0.1  # Preserve segment endpoint while breaking C1 continuity.
    with pytest.raises(ValueError, match='velocity discontinuity'):
        trajectory_points(compiled, joints, 1)


@pytest.mark.parametrize('speed', [0, -1, float('inf'), 1e-30, 1e30])
def test_invalid_speeds_rejected(metadata, project, speed):
    _, compiled = compile_project(project, metadata)
    with pytest.raises(ValueError, match='[Ss]peed|duration'):
        trajectory_points(compiled, compiled['robots'][0]['joints'], speed)


def test_static_file_needs_no_timed_goal(metadata):
    _, compiled = compile_project(new_project(metadata), metadata)
    assert trajectory_points(compiled, compiled['robots'][0]['joints'], 1) == []
