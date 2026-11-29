"""tracker_logic.py: state machine, lock rules, re-association and pose gating (no ROS)."""

import json
import math
import pathlib
import sys

import numpy as np
import pytest

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from follow_synthetic import HEIGHT, WIDTH, default_intrinsics, make_track, scan_of_people  # noqa: E402
from orion_follow import contract  # noqa: E402
from orion_follow.tracker_logic import (  # noqa: E402
    COASTING,
    IDLE,
    LOST,
    SEARCHING,
    TRACKING,
    FollowTracker,
    TrackerParams,
)

INTR = default_intrinsics()
DT = 1.0 / 15.0


def person(track_id, x, y, **kw):
    return make_track(INTR, track_id, x, y, **kw)


def feed(tracker, t, tracks, stamp=None):
    return tracker.on_tracks(t, t if stamp is None else stamp, WIDTH, HEIGHT, tracks)


def lock(tracker, t, track_id=None, reason="FOLLOW"):
    tracker.on_lock(t, track_id, reason)


def run_target(tracker, t0, seconds, track_id=1, x=5.0, y=0.0, rate=15.0):
    """Feed one stationary person; return (last time, poses)."""
    poses = []
    n = int(seconds * rate)
    for i in range(n):
        t = t0 + i / rate
        pose = feed(tracker, t, [person(track_id, x, y)])
        if pose:
            poses.append(pose)
    return t0 + n / rate, poses


def test_starts_idle_and_ignores_tracks():
    tr = FollowTracker()
    assert tr.state == IDLE
    assert feed(tr, 0.0, [person(1, 5.0, 0.0)]) is None
    s = tr.status(0.1)
    assert s["state"] == IDLE and s["track_id"] is None and s["range_m"] is None
    assert s["range_source"] == "none"


def test_lock_with_id_goes_searching_then_tracking():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=3)
    assert tr.status(0.0)["state"] == SEARCHING and tr.status(0.0)["track_id"] == 3
    # Another person is in view first: the lock only follows id 3.
    assert feed(tr, 0.1, [person(9, 4.0, 0.0)]) is None
    assert tr.state == SEARCHING
    pose = feed(tr, 0.2, [person(9, 4.0, 0.0), person(3, 5.0, 1.0)])
    assert pose is not None and pose.track_id == 3
    assert tr.state == TRACKING


def test_pose_matches_the_truth_and_bearing_sign_is_left_positive():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    pose = feed(tr, 0.0, [person(1, 5.0, 1.0, z=0.3)])
    assert pose.x == pytest.approx(5.0, abs=0.05)
    assert pose.y == pytest.approx(1.0, abs=0.05)
    assert pose.z == pytest.approx(0.3, abs=0.03)
    assert tr.status(0.0)["bearing_rad"] > 0.0
    tr2 = FollowTracker()
    lock(tr2, 0.0, track_id=1)
    assert feed(tr2, 0.0, [person(1, 5.0, -1.0)]).y < 0.0
    assert tr2.status(0.0)["bearing_rad"] < 0.0


def test_pose_carries_the_image_stamp_not_the_arrival_time():
    tr = FollowTracker()
    lock(tr, 10.0, track_id=1)
    pose = feed(tr, 10.1, [person(1, 5.0, 0.0)], stamp=10.0)
    assert pose.stamp == 10.0


def test_stale_measurements_never_produce_a_pose():
    tr = FollowTracker(TrackerParams(fresh_s=0.3))
    lock(tr, 10.0, track_id=1)
    assert feed(tr, 10.5, [person(1, 5.0, 0.0)], stamp=10.0) is None  # 0.5 s old on arrival
    assert tr.state == COASTING
    assert feed(tr, 10.6, [person(1, 5.0, 0.0)], stamp=10.35) is not None  # 0.25 s old: still fresh


def test_pose_rate_is_capped_at_max_rate_hz():
    tr = FollowTracker(TrackerParams(max_rate_hz=15.0))
    lock(tr, 0.0, track_id=1)
    poses = []
    for i in range(90):  # 3 s of frames at 30 Hz
        t = i / 30.0
        pose = feed(tr, t, [person(1, 5.0, 0.0)])
        if pose:
            poses.append(pose.stamp)
    assert len(poses) <= 3.0 * 15.0 + 1
    assert len(poses) >= 3.0 * 15.0 - 2
    assert min(np.diff(poses)) >= 1.0 / 15.0 - 1e-6


def test_states_when_tracks_stop_tracking_coasting_searching_lost():
    tr = FollowTracker(TrackerParams(fresh_s=0.3, coast_s=1.0, lost_s=3.0))
    lock(tr, 0.0, track_id=1)
    t, _ = run_target(tr, 0.0, 2.0)
    last = t - DT
    assert tr.state == TRACKING
    seen = {}
    for dt in (0.1, 0.35, 0.9, 1.2, 2.5, 3.2, 5.0):
        seen[dt] = tr.status(last + dt)["state"]
    assert seen[0.1] == TRACKING
    assert seen[0.35] == COASTING and seen[0.9] == COASTING
    assert seen[1.2] == SEARCHING and seen[2.5] == SEARCHING
    assert seen[3.2] == LOST and seen[5.0] == LOST


def test_coasting_reports_a_predicted_range_and_searching_only_a_bearing():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    t, _ = run_target(tr, 0.0, 2.0, x=5.0, y=1.0)
    last = t - DT
    coast = tr.status(last + 0.5)
    assert coast["state"] == COASTING
    assert coast["range_m"] == pytest.approx(math.hypot(5.0, 1.0), abs=0.2)
    assert coast["range_source"] == "monocular"
    assert coast["age_s"] == pytest.approx(0.5, abs=1e-6)
    search = tr.status(last + 2.0)
    assert search["state"] == SEARCHING
    assert search["range_m"] is None and search["range_source"] == "none"
    assert search["bearing_rad"] == pytest.approx(math.atan2(1.0, 5.0), abs=0.05)
    # Uncertainty grows while coasting.
    assert tr.status(last + 0.9)["range_sigma_m"] > tr.status(last + 0.1)["range_sigma_m"]


def test_no_pose_while_coasting_and_the_same_id_returning_resumes_tracking():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    t, _ = run_target(tr, 0.0, 2.0)
    for i in range(10):  # 0.67 s with nobody in view
        assert feed(tr, t + i * DT, []) is None
    assert tr.state == COASTING
    t2 = t + 10 * DT
    pose = feed(tr, t2, [person(1, 5.0, 0.0)])
    assert pose is not None and tr.state == TRACKING


def test_lost_waits_for_a_new_lock_and_ignores_tracks_until_then():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    t, _ = run_target(tr, 0.0, 1.0)
    tr.tick(t + 3.5)
    assert tr.state == LOST
    assert feed(tr, t + 3.6, [person(1, 5.0, 0.0)]) is None
    assert tr.state == LOST
    status = tr.status(t + 3.6)
    assert status["state"] == LOST and status["track_id"] is None and status["range_m"] is None
    lock(tr, t + 4.0, track_id=1)
    assert tr.state == SEARCHING
    assert feed(tr, t + 4.1, [person(1, 5.0, 0.0)]) is not None
    assert tr.state == TRACKING


def test_a_lock_that_never_finds_its_target_gives_up():
    tr = FollowTracker(TrackerParams(search_timeout_s=10.0))
    lock(tr, 0.0, track_id=5)
    tr.tick(9.0)
    assert tr.state == SEARCHING
    tr.tick(10.5)
    assert tr.state == LOST


def test_null_lock_picks_the_most_central_person():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=None)
    tracks = [person(1, 4.0, 1.5), person(2, 6.0, 0.1), person(3, 3.0, -1.0)]
    pose = feed(tr, 0.0, tracks)
    assert pose.track_id == 2
    assert tr.status(0.0)["track_id"] == 2
    # It sticks with that person even when someone else becomes more central.
    pose = feed(tr, DT, [person(1, 4.0, 0.0), person(2, 6.0, 0.15)])
    assert pose.track_id == 2


def test_null_lock_needs_a_valid_range():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=None)
    no_range = person(1, 4.0, 0.0)
    no_range["keypoints"] = [[0.0, 0.0, 0.0] for _ in range(17)]
    no_range["box"] = [300.0, 0.0, 340.0, 479.0]  # clipped, no keypoints: no monocular cue
    ranged = person(2, 5.0, 1.5)
    pose = feed(tr, 0.0, [no_range, ranged])
    assert pose.track_id == 2


def test_repeated_lock_for_the_followed_person_keeps_the_filter():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    run_target(tr, 0.0, 1.0)
    lock(tr, 1.1, track_id=1)
    assert tr.state == TRACKING
    lock(tr, 1.1, track_id=None)
    assert tr.state == TRACKING and tr.status(1.1)["track_id"] == 1


def test_a_lock_on_another_id_switches_target():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    run_target(tr, 0.0, 1.0)
    lock(tr, 1.1, track_id=2)
    assert tr.state == SEARCHING and tr.status(1.1)["track_id"] == 2


def test_release_returns_to_idle_and_stops_poses():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    run_target(tr, 0.0, 1.0)
    lock(tr, 1.1, track_id=None, reason="RELEASE")
    assert tr.state == IDLE
    assert feed(tr, 1.2, [person(1, 5.0, 0.0)]) is None
    assert tr.status(1.2)["state"] == IDLE


def test_mode_idle_releases_but_only_on_a_transition():
    tr = FollowTracker()
    tr.on_mode("IDLE")  # the latched start-up message must not cancel a lock that raced it
    lock(tr, 0.0, track_id=1)
    assert tr.state == SEARCHING
    tr.on_mode("FOLLOW")
    run_target(tr, 0.0, 1.0)
    tr.on_mode("STAY")  # STAY and COME keep tracking
    assert tr.state == TRACKING
    tr.on_mode("IDLE")
    assert tr.state == IDLE


def test_reassociates_a_new_id_near_the_predicted_position():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    t, _ = run_target(tr, 0.0, 2.0, x=5.0, y=0.5)
    for i in range(6):  # Orion drops id 1 for 0.4 s
        feed(tr, t + i * DT, [])
    t2 = t + 6 * DT
    pose = feed(tr, t2, [person(7, 5.1, 0.55)])
    assert pose is not None and pose.track_id == 7
    assert tr.status(t2)["track_id"] == 7 and tr.state == TRACKING


def test_does_not_adopt_a_new_id_outside_the_gate():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    t, _ = run_target(tr, 0.0, 2.0, x=5.0, y=0.0)
    feed(tr, t, [])
    assert feed(tr, t + DT, [person(7, 5.0, 3.5)]) is None
    assert tr.status(t + DT)["track_id"] == 1


def test_does_not_adopt_a_bystander_who_was_in_view_with_the_target():
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    t = 0.0
    for i in range(30):
        t = i * DT
        feed(tr, t, [person(1, 5.0, 0.0), person(2, 5.3, 0.4)])
    feed(tr, t + DT, [person(2, 5.3, 0.4)])  # target occluded, bystander remains inside the gate
    assert tr.status(t + DT)["track_id"] == 1
    assert tr.state in (TRACKING, COASTING)


def test_reassociation_gate_grows_with_missing_time():
    params = TrackerParams(reassoc_gate_m=0.5, reassoc_speed_mps=1.0)
    tr = FollowTracker(params)
    lock(tr, 0.0, track_id=1)
    t, _ = run_target(tr, 0.0, 2.0, x=5.0, y=0.0)
    last = t - DT
    assert feed(tr, last + 0.3, [person(7, 5.0, 1.0)]) is None  # 1.0 m away after 0.3 s: outside 0.8
    pose = feed(tr, last + 0.9, [person(7, 5.0, 1.0)])  # gate is now 1.4 m
    assert pose is not None and pose.track_id == 7


def test_a_jump_of_the_locked_id_is_gated_then_the_filter_restarts():
    tr = FollowTracker(TrackerParams(reinit_after_rejects=3))
    lock(tr, 0.0, track_id=1)
    t, _ = run_target(tr, 0.0, 2.0, x=5.0, y=0.0)
    results = []
    for i in range(4):
        results.append(feed(tr, t + i * DT, [person(1, 8.0, 3.0)]))
    assert results[0] is None and results[1] is None  # rejected by the gate
    assert results[2] is not None  # third rejection restarts the filter at the new place
    assert results[2].x == pytest.approx(8.0, abs=0.3)


def test_lidar_improves_the_range_and_calibrates_the_torso():
    """True torso 0.6 m vs the 0.5 m prior: monocular alone reads 17 % far; lidar fixes it."""
    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    x = 5.0
    errs_first, errs_late = [], []
    for i in range(40):
        t = i * DT
        ranges, a0, da = scan_of_people([(x, 0.0)], laser_xy=(0.0, 0.0))
        angles = a0 + da * np.arange(len(ranges))
        ok = np.isfinite(ranges)
        pts = np.stack([ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])], axis=1)
        tr.add_scan(t, pts)
        pose = feed(tr, t, [person(1, x, 0.0, torso_length=0.6)])
        if pose and i < 3:
            errs_first.append(abs(pose.x - x))
        if pose and i >= 30:
            errs_late.append(abs(pose.x - x))
    assert tr.status(40 * DT - DT)["range_source"] == "fused"
    assert max(errs_late) < 0.1
    # Now the lidar disappears: calibrated monocular still reads the right range.
    tr._scans.clear()
    for i in range(40, 60):
        t = i * DT
        pose = feed(tr, t, [person(1, x, 0.0, torso_length=0.6)])
    assert tr.status(59 * DT)["range_source"] == "monocular"
    assert abs(pose.x - x) < 0.15


def test_depth_source_is_used_when_frames_arrive():
    from follow_synthetic import torso_polygon_depth_frame
    from orion_follow.range_fusion import DepthFrame

    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    track = person(1, 4.0, 0.0, torso_length=0.6)
    tr.add_depth(DepthFrame(0.0, torso_polygon_depth_frame(INTR, track, 4.0), 0.001))
    pose = feed(tr, 0.0, [track])
    assert tr.status(0.0)["range_source"] == "fused"  # depth and monocular agree within 3 sigma
    assert pose.x == pytest.approx(4.0, abs=0.1)


def test_disagreeing_sources_use_the_nearer_one():
    """Depth reads 0.6 m beyond the lidar; monocular agrees with the lidar: the lidar group is nearer."""
    from follow_synthetic import torso_polygon_depth_frame
    from orion_follow.range_fusion import DepthFrame

    tr = FollowTracker()
    lock(tr, 0.0, track_id=1)
    track = person(1, 4.0, 0.0)
    ranges, a0, da = scan_of_people([(4.0, 0.0)], laser_xy=(0.0, 0.0))
    angles = a0 + da * np.arange(len(ranges))
    ok = np.isfinite(ranges)
    tr.add_scan(0.0, np.stack([ranges[ok] * np.cos(angles[ok]), ranges[ok] * np.sin(angles[ok])], axis=1))
    tr.add_depth(DepthFrame(0.0, torso_polygon_depth_frame(INTR, track, 4.6), 0.001))
    pose = feed(tr, 0.0, [track])
    assert tr.disagree_count == 1
    assert pose.x == pytest.approx(4.0, abs=0.15)


def test_status_matches_the_contract_schema():
    tr = FollowTracker()
    keys = {"stamp", "state", "track_id", "range_m", "range_sigma_m", "range_source", "bearing_rad", "age_s"}
    for setup in ("idle", "searching", "tracking", "coasting", "lost"):
        tr = FollowTracker()
        now = 0.0
        if setup != "idle":
            lock(tr, 0.0, track_id=1)
        if setup in ("tracking", "coasting", "lost"):
            now, _ = run_target(tr, 0.0, 1.0)
        if setup == "coasting":
            now += 0.5
        if setup == "lost":
            now += 4.0
        s = tr.status(now)
        assert set(s) == keys
        assert s["state"] in contract.TRACKER_STATES
        assert s["range_source"] in contract.RANGE_SOURCES
        decoded = contract.decode(contract.encode(s))  # JSON round trip with the version stamp
        assert decoded["v"] == contract.SCHEMA_VERSION
        json.dumps(s)
        if setup == "tracking":
            assert s["range_m"] == pytest.approx(5.0, abs=0.1) and s["age_s"] is not None
            assert s["range_sigma_m"] > 0.0
