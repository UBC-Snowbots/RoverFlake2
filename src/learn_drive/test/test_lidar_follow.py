"""Tests for the follow logic in scripts/lidar_follow.py (no ROS needed)."""
import importlib.util
import math
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'lidar_follow.py'
spec = importlib.util.spec_from_file_location('lidar_follow', SCRIPT)
lf = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lf)

ANGLE_MIN, STEP = math.radians(-60), math.radians(1)      # one reading per degree, +-60 degrees


def scan(*legs):
    """Scan with a small blob at each (angle in degrees, range in m), nothing else."""
    ranges = [math.inf] * 121
    for deg, r in legs:
        for i in range(deg + 60 - 1, deg + 60 + 2):     # three readings = a person-sized blob
            ranges[i] = r
    return ranges


def xy(deg, r):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))


BYSTANDER = (10, 1.5)       # the closest thing, a bit to the left
ASTRONAUT = (-20, 2.5)      # further away, to the right


def follower(source='astronaut', mode='FOLLOW'):
    f = lf.Follower(lf.Settings(target_source=source))
    if mode:
        f.set_mode(mode)
    return f


def update(f, now, *legs):
    f.update(scan(*legs), ANGLE_MIN, STEP, now)


def near(point, leg):
    return math.hypot(point[0] - xy(*leg)[0], point[1] - xy(*leg)[1]) < 0.1


def test_default_locks_closest_blob_in_front():
    f = follower('lidar', mode=None)
    update(f, 0.0, BYSTANDER, ASTRONAUT)
    assert f.event == 'locked'
    assert near(f.target, BYSTANDER)
    assert f.command(0.0)[2] == 'following'


def test_astronaut_mode_needs_orion_to_lock():
    f = follower()
    update(f, 0.0, BYSTANDER, ASTRONAUT)
    assert f.target is None
    assert f.command(0.0) == (0.0, 0.0, 'searching')


def test_astronaut_mode_locks_blob_near_orion_not_closer_bystander():
    f = follower()
    f.set_astronaut(*xy(*ASTRONAUT), now=0.0)
    update(f, 0.1, BYSTANDER, ASTRONAUT)
    assert f.event == 'locked'
    assert near(f.target, ASTRONAUT)


def test_orion_too_far_from_any_blob_is_not_a_match():
    f = follower()
    f.set_astronaut(3.0, 1.5, now=0.0)
    update(f, 0.1, BYSTANDER, ASTRONAUT)
    assert f.target is None


def test_stale_orion_position_is_ignored():
    f = follower()
    f.set_astronaut(*xy(*ASTRONAUT), now=0.0)
    update(f, 0.6, BYSTANDER, ASTRONAUT)            # older than astronaut_max_age (0.5 s)
    assert f.target is None


def test_switches_to_the_blob_orion_points_at():
    f = follower()
    f.set_astronaut(*xy(*BYSTANDER), now=0.0)
    update(f, 0.1, BYSTANDER, ASTRONAUT)
    assert near(f.target, BYSTANDER)
    f.set_astronaut(*xy(*ASTRONAUT), now=0.2)
    update(f, 0.3, BYSTANDER, ASTRONAUT)
    assert f.event == 'switched'
    assert near(f.target, ASTRONAUT)


def test_keeps_tracking_while_orion_agrees():
    f = follower()
    f.set_astronaut(*xy(*ASTRONAUT), now=0.0)
    update(f, 0.1, ASTRONAUT)
    f.set_astronaut(*xy(-18, 2.4), now=0.2)           # walked a little: same person
    update(f, 0.3, (-18, 2.4), BYSTANDER)
    assert f.event is None
    assert near(f.target, (-18, 2.4))


def test_mode_other_than_follow_stops_and_unlocks():
    f = follower()
    f.set_astronaut(*xy(*ASTRONAUT), now=0.0)
    update(f, 0.1, ASTRONAUT)
    assert f.command(0.1)[0] > 0.0
    f.set_mode('STAY')
    assert f.target is None
    assert f.command(0.1) == (0.0, 0.0, 'waiting for FOLLOW')
    f.set_astronaut(*xy(*ASTRONAUT), now=0.2)
    update(f, 0.3, ASTRONAUT)
    assert f.target is None                           # still not FOLLOW
    f.set_mode('FOLLOW')
    assert f.target is None                           # needs a fresh position again
    f.set_astronaut(*xy(*ASTRONAUT), now=0.4)
    update(f, 0.5, ASTRONAUT)
    assert near(f.target, ASTRONAUT)


def test_no_mode_yet_means_waiting():
    f = follower(mode=None)
    f.set_astronaut(*xy(*ASTRONAUT), now=0.0)
    update(f, 0.1, ASTRONAUT)
    assert f.target is None
    assert f.command(0.1)[2] == 'waiting for FOLLOW'


def test_after_lost_it_only_relocks_with_orion():
    f = follower()
    f.set_astronaut(*xy(*ASTRONAUT), now=0.0)
    update(f, 0.1, ASTRONAUT)
    now = 0.1
    while f.target is not None and now < 5.0:         # the person disappears
        now += 0.2
        update(f, now)
    assert f.event == 'lost'
    now += 0.2
    update(f, now, ASTRONAUT)                         # visible again, but Orion says nothing
    assert f.target is None
    f.set_astronaut(*xy(*ASTRONAUT), now=now)
    now += 0.1
    update(f, now, ASTRONAUT)
    assert f.event == 'locked'
