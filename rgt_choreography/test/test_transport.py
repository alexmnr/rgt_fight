import pytest
from rgt_choreography.animation import Animation, compile_project, new_project
from rgt_choreography.transport import Transport


@pytest.fixture
def transport(metadata, project):
    _, c = compile_project(project, metadata)
    t = Transport(Animation(c), 100)
    t.readiness(True, '', 100)
    return t


def test_shared_time_and_delayed_callbacks(transport):
    t = transport
    t.command('play', 0, 100)
    assert t.tick(100.004) == t.animation.evaluate(0)
    # Callback delay skips directly to the common elapsed time for all 12 joints.
    pose = t.tick(102.004)
    assert t.playhead == pytest.approx(2)
    assert pose == pytest.approx(t.animation.evaluate(2))
    assert pose['ur20_j0'] == pose['nex10_j0']


def test_pause_resume_speed_and_seek(transport):
    t = transport
    t.command('play', 0, 100)
    t.tick(100)
    t.command('pause', 0, 101)
    held = dict(t.pose)
    assert t.tick(110) == held and t.playhead == 1
    t.command('play', 0, 110)
    t.tick(110)
    t.command('speed', 2, 111)
    assert t.playhead == 2
    t.tick(111.5)
    assert t.playhead == 3
    t.command('seek', 0.3, 112)
    assert not t.playing and t.pose == t.animation.evaluate(0.3)
    t.command('reset', 0, 113)
    assert t.playhead == 0


def test_exact_final_hold_and_replay(transport):
    t = transport
    t.command('play', 0, 100)
    t.tick(100)
    t.tick(900)
    assert not t.playing and t.playhead == t.animation.duration
    final = t.animation.evaluate(t.animation.duration)
    assert t.pose == final and t.tick(1000) == final
    t.command('play', 0, 1100)
    assert t.playhead == 0 and t.pose == t.animation.evaluate(0)


def test_controller_loss_never_automatically_resumes(transport):
    t = transport
    t.command('play', 0, 100)
    t.tick(100)
    t.readiness(False, 'controller lost', 101)
    assert not t.playing
    with pytest.raises(ValueError, match='controller lost'):
        t.command('play', 0, 102)
    t.readiness(True, '', 103)
    assert not t.playing


def test_preview_pauses_without_changing_animation(transport):
    t = transport
    t.command('play', 0, 100)
    t.tick(100)
    draft = {name: 0.12 for name in t.pose}
    t.preview(draft, 101)
    assert not t.playing and t.tick(102) == draft
    t.command('seek', 1, 103)
    assert t.pose != draft


def test_static_pose(metadata):
    _, c = compile_project(new_project(metadata), metadata)
    t = Transport(Animation(c), 0)
    t.readiness(True, '', 0)
    t.command('play', 0, 0)
    assert not t.playing and t.tick(10) == c['initial_pose']


@pytest.mark.parametrize('command,value', [('speed', 0), ('speed', -1), ('speed', float('nan')),
                                         ('seek', -1), ('seek', 999), ('seek', float('inf')),
                                         ('unknown', 1)])
def test_invalid_transport_is_transactional(transport, command, value):
    t = transport
    before = (t.playhead, t.playing, t.speed, dict(t.pose))
    with pytest.raises(ValueError):
        t.command(command, value, 101)
    assert (t.playhead, t.playing, t.speed, t.pose) == before


def test_unrestricted_positive_speed(transport):
    transport.command('speed', 1e100, 100)
    transport.command('play', 0, 100)
    transport.tick(100)
    transport.tick(100.004)
    assert transport.playhead == transport.animation.duration
