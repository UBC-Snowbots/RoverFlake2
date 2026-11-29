"""Pure state machine tests for orion_follow.mission. No ROS needed."""

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from orion_follow.mission import (  # noqa: E402
    Command,
    HandoffRequest,
    LockRequest,
    MissionConfig,
    MissionMachine,
    Pose,
    Status,
)

CFG = MissionConfig(
    debounce_s=1.0,
    pose_fresh_s=0.5,
    status_stale_s=2.0,
    lost_hold_s=8.0,
    come_arrive_m=2.5,
    come_timeout_s=30.0,
)


class Rig:
    """A machine plus a clock, so tests read as a script."""

    def __init__(self, config=CFG):
        self.m = MissionMachine(config)
        self.t = 100.0

    def advance(self, dt):
        self.t += dt
        return self.m.tick(self.t)

    def cmd(self, command, source="cli", track_id=None, dt=2.0):
        """Send a command after dt seconds (the default clears any debounce window)."""
        self.t += dt
        return self.m.on_command(Command(command, source, track_id), self.t)

    def pose(self, x=4.0, y=0.5, z=0.0, stamp=None, dt=0.0):
        self.t += dt
        return self.m.on_pose(Pose(x, y, z, self.t if stamp is None else stamp), self.t)

    def status(self, state="TRACKING", track_id=None, range_m=None, dt=0.0):
        self.t += dt
        return self.m.on_status(Status(state, track_id, range_m), self.t)

    def tracking(self, track_id=7, range_m=4.0):
        """A fresh pose and a TRACKING status, as the tracker produces while it holds the lock."""
        self.pose()
        return self.status("TRACKING", track_id, range_m)

    def with_pose(self, command, source="cli", track_id=None, **pose):
        """A fresh pose, then the command 0.1 s later (inside pose_fresh_s)."""
        self.pose(dt=2.0, **pose)
        return self.cmd(command, source, track_id, dt=0.1)


@pytest.fixture
def rig():
    return Rig()


# ---------------------------------------------------------------- parsing


def test_command_from_payload_defaults():
    cmd = Command.from_payload({"v": 1, "command": "STAY"})
    assert (cmd.command, cmd.source, cmd.track_id) == ("STAY", "cli", None)


@pytest.mark.parametrize(
    "payload",
    [
        {"command": "DANCE"},
        {"command": "FOLLOW", "source": "telepathy"},
        {"command": "FOLLOW", "track_id": "3"},
        {"command": "FOLLOW", "track_id": True},
        {"source": "cli"},
    ],
)
def test_command_from_payload_rejects_bad_input(payload):
    with pytest.raises(ValueError):
        Command.from_payload(payload)


def test_status_rejects_unknown_state():
    with pytest.raises(ValueError):
        Status.from_payload({"state": "DANCING"})


def test_status_from_payload_reads_range_and_track():
    status = Status.from_payload({"v": 1, "state": "TRACKING", "track_id": 4, "range_m": 3.2})
    assert (status.state, status.track_id, status.range_m) == ("TRACKING", 4, 3.2)


# ---------------------------------------------------------------- start and FOLLOW


def test_starts_idle(rig):
    assert rig.m.mode == "IDLE"
    assert not rig.advance(5.0)


def test_follow_gesture_with_track_id_locks_and_sets_follow(rig):
    actions = rig.cmd("FOLLOW", "gesture", 5)
    assert rig.m.mode == "FOLLOW"
    assert actions.mode == "FOLLOW"
    assert actions.locks == [LockRequest(5, "FOLLOW")]
    assert any("mode IDLE -> FOLLOW" in e for e in actions.events)


@pytest.mark.parametrize("source", ["voice", "cli", "button"])
def test_follow_without_track_id_sends_null_lock(rig, source):
    actions = rig.cmd("FOLLOW", source)
    assert rig.m.mode == "FOLLOW"
    assert actions.locks == [LockRequest(None, "FOLLOW")]


@pytest.mark.parametrize("previous", ["STAY", "COME", "FETCH", "GIVE", "CANCEL"])
def test_follow_from_every_other_mode_locks_and_follows(previous):
    rig = Rig()
    rig.with_pose(previous)
    assert rig.m.mode == ("IDLE" if previous == "CANCEL" else previous)
    rig.status("SEARCHING")  # no lock held, so FOLLOW must send a lock request
    actions = rig.cmd("FOLLOW", "voice")
    assert rig.m.mode == "FOLLOW"
    assert actions.locks == [LockRequest(None, "FOLLOW")]


# ---------------------------------------------------------------- STAY


def test_stay_sets_mode_without_touching_the_lock(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    actions = rig.cmd("STAY")
    assert rig.m.mode == "STAY"
    assert actions.mode == "STAY"
    assert actions.locks == []  # the tracker keeps tracking


def test_stay_from_idle_is_accepted(rig):
    rig.cmd("STAY")
    assert rig.m.mode == "STAY"


def test_stay_while_staying_is_a_noop(rig):
    rig.cmd("STAY")
    actions = rig.cmd("STAY")
    assert actions.mode is None
    assert rig.m.mode == "STAY"


def test_follow_after_stay_with_held_lock_resumes_without_new_lock(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    rig.cmd("STAY")
    rig.tracking(7)
    actions = rig.cmd("FOLLOW", "voice", dt=0.1)
    assert rig.m.mode == "FOLLOW"
    assert actions.locks == []  # a new null lock could make the tracker re-pick a person
    assert any("keeping the existing lock" in e for e in actions.events)


def test_follow_after_stay_with_lost_lock_sends_lock(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    rig.cmd("STAY")
    rig.status("LOST", dt=0.1)
    actions = rig.cmd("FOLLOW", "voice")
    assert actions.locks == [LockRequest(None, "FOLLOW")]


# ---------------------------------------------------------------- debounce and dedup


def test_identical_command_within_debounce_is_ignored(rig):
    rig.cmd("FOLLOW", "voice")
    first = rig.cmd("STAY")
    again = rig.cmd("STAY", dt=0.4)
    assert first.mode == "STAY"
    assert "debounce" in again.events[0]
    assert again.mode is None


def test_repeated_follow_within_debounce_sends_one_lock(rig):
    first = rig.cmd("FOLLOW", "voice")
    second = rig.cmd("FOLLOW", "voice", dt=0.3)
    third = rig.cmd("FOLLOW", "button", dt=0.3)  # same command and track, other source
    assert len(first.locks) == 1
    assert second.locks == [] and "debounce" in second.events[0]
    assert third.locks == [] and "debounce" in third.events[0]


def test_debounce_window_expires(rig):
    rig.pose(dt=2.0)
    rig.cmd("FETCH", dt=0.1)
    inside = rig.cmd("FETCH", dt=0.9)
    assert inside.handoff is None and "debounce" in inside.events[0]
    rig.pose(dt=0.1)
    outside = rig.cmd("FETCH", dt=0.2)  # 1.2 s after the first FETCH
    assert outside.handoff is not None


def test_different_commands_do_not_debounce_each_other(rig):
    rig.cmd("FOLLOW", "voice")
    stay = rig.cmd("STAY", dt=0.05)
    assert stay.mode == "STAY"


def test_same_command_with_other_track_is_not_a_repeat(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    other = rig.cmd("FOLLOW", "cli", 9, dt=0.05)
    assert other.locks == [LockRequest(9, "FOLLOW")]


def test_rejected_command_does_not_start_debounce(rig):
    rejected = rig.cmd("COME")  # no pose
    assert rig.m.mode == "IDLE" and "rejected" in rejected.events[0]
    rig.pose(dt=0.05)
    accepted = rig.cmd("COME", dt=0.05)  # well inside what would be the debounce window
    assert accepted.come_goal is not None


def test_gesture_follow_for_same_track_while_following_is_ignored(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    actions = rig.cmd("FOLLOW", "gesture", 7, dt=1.2)
    assert actions.locks == [] and actions.mode is None
    assert "already following" in actions.events[0]


def test_gesture_follow_for_the_track_the_tracker_reports_is_a_repeat(rig):
    """Orion's ids change; the tracker status carries the id it follows now."""
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(9)  # the tracker re-associated the astronaut to Orion track 9
    actions = rig.cmd("FOLLOW", "gesture", 9, dt=0.1)
    assert actions.locks == []
    assert "already following" in actions.events[0]


def test_follow_without_track_id_while_following_is_ignored(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    actions = rig.cmd("FOLLOW", "voice", dt=0.1)
    assert actions.locks == [] and "already following" in actions.events[0]


# ---------------------------------------------------------------- retargeting


def test_gesture_from_another_track_does_not_retarget_while_lock_is_held(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    actions = rig.cmd("FOLLOW", "gesture", 12, dt=0.1)
    assert actions.locks == []
    assert rig.m.mode == "FOLLOW"
    assert "does not retarget" in actions.events[0]


def test_gesture_from_another_track_is_also_ignored_in_stay(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    rig.cmd("STAY")
    rig.tracking(7)
    actions = rig.cmd("FOLLOW", "gesture", 12, dt=0.1)
    assert actions.locks == []
    assert rig.m.mode == "STAY"


def test_rejected_gesture_can_be_repeated_without_waiting_for_debounce(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    rig.cmd("FOLLOW", "gesture", 12, dt=0.1)
    rig.status("LOST", dt=0.1)
    actions = rig.cmd("FOLLOW", "gesture", 12, dt=0.2)
    assert actions.locks == [LockRequest(12, "FOLLOW")]


def test_operator_follow_with_other_track_retargets(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    actions = rig.cmd("FOLLOW", "cli", 12, dt=0.1)
    assert actions.locks == [LockRequest(12, "FOLLOW")]
    assert rig.m.mode == "FOLLOW"


def test_gesture_retargets_while_tracker_is_still_searching(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.status("SEARCHING", dt=0.1)
    actions = rig.cmd("FOLLOW", "gesture", 12, dt=0.5)
    assert actions.locks == [LockRequest(12, "FOLLOW")]


def test_gesture_for_the_requested_track_while_searching_is_ignored(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.status("SEARCHING", dt=0.1)
    actions = rig.cmd("FOLLOW", "gesture", 7, dt=0.5)
    assert actions.locks == []


def test_gesture_retargets_after_the_target_is_lost(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    rig.status("LOST", dt=0.6)
    actions = rig.cmd("FOLLOW", "gesture", 12, dt=1.0)
    assert actions.locks == [LockRequest(12, "FOLLOW")]


def test_gesture_retargets_when_tracker_status_is_stale(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    actions = rig.cmd("FOLLOW", "gesture", 12, dt=CFG.status_stale_s + 0.5)
    assert actions.locks == [LockRequest(12, "FOLLOW")]


# ---------------------------------------------------------------- CANCEL


def test_cancel_releases_lock_and_goes_idle(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    actions = rig.cmd("CANCEL")
    assert rig.m.mode == "IDLE"
    assert actions.mode == "IDLE"
    assert actions.locks == [LockRequest(None, "RELEASE")]


@pytest.mark.parametrize("previous", ["STAY", "COME", "FETCH", "GIVE"])
def test_cancel_from_every_mode(previous):
    rig = Rig()
    rig.with_pose(previous)
    assert rig.m.mode == previous
    actions = rig.cmd("CANCEL", dt=0.1)
    assert rig.m.mode == "IDLE"
    assert actions.locks == [LockRequest(None, "RELEASE")]


def test_cancel_from_idle_still_releases(rig):
    actions = rig.cmd("CANCEL")
    assert actions.mode is None
    assert actions.locks == [LockRequest(None, "RELEASE")]


def test_follow_after_cancel_sends_a_fresh_lock_even_with_stale_tracking_status(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    rig.cmd("CANCEL", dt=0.1)
    rig.status("TRACKING", 7, 4.0, dt=0.05)  # published before the tracker saw the release
    actions = rig.cmd("FOLLOW", "voice", dt=0.1)
    assert actions.locks == [LockRequest(None, "FOLLOW")]


# ---------------------------------------------------------------- COME


def test_come_without_pose_is_rejected(rig):
    actions = rig.cmd("COME")
    assert rig.m.mode == "IDLE"
    assert actions.come_goal is None and actions.mode is None
    assert "rejected" in actions.events[0] and "no pose yet" in actions.events[0]


def test_come_with_stale_pose_is_rejected(rig):
    rig.pose()
    actions = rig.cmd("COME", dt=CFG.pose_fresh_s + 0.2)
    assert actions.come_goal is None
    assert "rejected" in actions.events[0]
    assert rig.m.mode == "IDLE"


def test_come_publishes_last_fresh_pose_once_and_sets_come(rig):
    rig.pose(x=3.0, y=-1.0, stamp=555.5)
    rig.pose(x=4.5, y=0.25, stamp=556.0, dt=0.1)
    actions = rig.cmd("COME", dt=0.2)
    assert rig.m.mode == "COME"
    assert actions.mode == "COME"
    assert actions.come_goal == Pose(4.5, 0.25, 0.0, 556.0, "camera_link")
    for _ in range(5):  # nothing republishes the goal
        assert rig.pose(dt=0.1).come_goal is None
        assert rig.advance(0.1).come_goal is None


def test_come_does_not_change_the_lock(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    actions = rig.with_pose("COME")
    assert actions.locks == []


def test_come_arrival_by_range_returns_to_stay(rig):
    rig.with_pose("COME")
    far = rig.status("TRACKING", 7, 5.0, dt=0.1)
    assert far.mode is None and rig.m.mode == "COME"
    near = rig.status("TRACKING", 7, 2.4, dt=0.5)
    assert near.mode == "STAY" and rig.m.mode == "STAY"
    assert "arrived" in near.events[0]


def test_come_arrival_threshold_is_inclusive(rig):
    rig.with_pose("COME")
    rig.status("TRACKING", 7, CFG.come_arrive_m, dt=0.1)
    assert rig.m.mode == "STAY"


def test_come_ignores_a_status_from_before_the_command(rig):
    rig.pose(dt=1.0)
    rig.status("TRACKING", 7, 1.9)  # already close, but reported before COME
    rig.cmd("COME", dt=0.05)
    assert rig.m.mode == "COME"
    rig.status("TRACKING", 7, 1.9, dt=0.1)  # a report after it counts
    assert rig.m.mode == "STAY"


@pytest.mark.parametrize("state", ["COASTING", "SEARCHING", "LOST"])
def test_come_arrival_needs_tracking_status(rig, state):
    rig.with_pose("COME")
    rig.status(state, 7, 1.0, dt=0.1)
    assert rig.m.mode == "COME"


def test_come_arrival_needs_a_range(rig):
    rig.with_pose("COME")
    rig.status("TRACKING", 7, None, dt=0.1)
    assert rig.m.mode == "COME"


def test_come_times_out_to_stay_without_status(rig):
    rig.with_pose("COME")
    rig.advance(CFG.come_timeout_s - 1.0)
    assert rig.m.mode == "COME"
    actions = rig.advance(1.0)
    assert actions.mode == "STAY"
    assert "timed out" in actions.events[0]


def test_come_timeout_applies_when_astronaut_stays_far(rig):
    rig.with_pose("COME")
    for _ in range(int(CFG.come_timeout_s) + 1):
        rig.status("TRACKING", 7, 6.0, dt=1.0)
    assert rig.m.mode == "STAY"


def test_second_come_reissues_goal_and_restarts_timeout(rig):
    rig.with_pose("COME")
    rig.advance(20.0)
    again = rig.with_pose("COME", x=8.0, stamp=777.0)
    assert again.mode is None  # already COME
    assert again.come_goal.x == 8.0
    rig.advance(CFG.come_timeout_s - 3.0)  # 27 s after the second goal, 49 s after the first
    assert rig.m.mode == "COME"
    rig.advance(4.0)
    assert rig.m.mode == "STAY"


def test_command_during_come_replaces_it(rig):
    rig.with_pose("COME")
    rig.cmd("STAY", dt=0.1)
    assert rig.m.mode == "STAY"
    rig.advance(CFG.come_timeout_s * 2)
    assert rig.m.mode == "STAY"
    assert not rig.advance(1.0)  # the old COME timeout does not fire later


# ---------------------------------------------------------------- FETCH and GIVE


@pytest.mark.parametrize("action", ["FETCH", "GIVE"])
def test_handoff_carries_current_pose_and_sets_mode(rig, action):
    actions = rig.with_pose(action, x=2.0, y=1.0, z=0.1, stamp=42.0)
    assert rig.m.mode == action
    assert actions.mode == action
    assert actions.handoff == HandoffRequest(action, Pose(2.0, 1.0, 0.1, 42.0, "camera_link"))
    assert actions.locks == [] and actions.come_goal is None


@pytest.mark.parametrize("action", ["FETCH", "GIVE"])
def test_handoff_without_fresh_pose_sends_null_pose(rig, action):
    rig.pose()
    actions = rig.cmd(action, dt=CFG.pose_fresh_s + 0.5)
    assert actions.handoff == HandoffRequest(action, None)
    assert rig.m.mode == action


@pytest.mark.parametrize("action", ["FETCH", "GIVE"])
def test_handoff_without_any_pose_sends_null_pose(rig, action):
    actions = rig.cmd(action)
    assert actions.handoff == HandoffRequest(action, None)


def test_handoff_mode_holds_until_the_next_command(rig):
    rig.with_pose("FETCH")
    rig.advance(CFG.come_timeout_s * 4)
    assert rig.m.mode == "FETCH"


def test_fetch_then_give_switches_mode(rig):
    rig.with_pose("FETCH")
    actions = rig.with_pose("GIVE")
    assert actions.mode == "GIVE" and actions.handoff.action == "GIVE"


# ---------------------------------------------------------------- lost target


def lose_target(rig):
    """FOLLOW with a held lock, then the tracker reports LOST and poses stop. Returns the time."""
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    rig.status("LOST", 7, None, dt=0.1)
    rig.advance(CFG.pose_fresh_s)  # the last pose is now stale, the loss starts here
    assert rig.m.mode == "FOLLOW"
    return rig.t


def test_follow_survives_a_short_loss_and_resumes(rig):
    lose_target(rig)
    assert rig.advance(CFG.lost_hold_s - 1.0).mode is None
    assert rig.m.mode == "FOLLOW"
    rig.status("TRACKING", 7, 4.0, dt=0.1)  # re-acquired within the hold time
    rig.advance(CFG.lost_hold_s * 0.9)  # the earlier loss no longer counts
    assert rig.m.mode == "FOLLOW"


def test_lost_longer_than_hold_releases_and_goes_to_stay(rig):
    start = lose_target(rig)
    rig.advance(CFG.lost_hold_s - 0.5)
    assert rig.m.mode == "FOLLOW"
    actions = rig.advance(0.5)
    assert rig.t - start == pytest.approx(CFG.lost_hold_s)
    assert actions.mode == "STAY" and rig.m.mode == "STAY"
    assert actions.locks == [LockRequest(None, "RELEASE")]
    assert "lost" in actions.events[0]


def test_fresh_pose_keeps_follow_alive_even_if_status_says_lost(rig):
    lose_target(rig)
    for _ in range(int(CFG.lost_hold_s) * 4):
        rig.pose(dt=0.25)
    assert rig.m.mode == "FOLLOW"


def test_searching_status_counts_as_unavailable(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    for _ in range(int(CFG.lost_hold_s) + 2):
        rig.status("SEARCHING", None, None, dt=1.0)
    assert rig.m.mode == "STAY"


def test_coasting_does_not_count_as_lost(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.tracking(7)
    for _ in range(int(CFG.lost_hold_s) * 3):
        rig.status("COASTING", 7, 4.0, dt=1.0)
    assert rig.m.mode == "FOLLOW"


def test_silent_tracker_counts_as_lost(rig):
    rig.cmd("FOLLOW", "voice")
    rig.advance(CFG.lost_hold_s + 1.0)
    assert rig.m.mode == "STAY"


def test_lost_fallback_only_applies_in_follow(rig):
    rig.cmd("STAY")
    rig.advance(CFG.lost_hold_s * 3)
    assert rig.m.mode == "STAY"
    other = Rig()
    other.with_pose("FETCH")
    other.advance(CFG.lost_hold_s * 3)
    assert other.m.mode == "FETCH"


def test_follow_after_lost_fallback_sends_a_new_lock(rig):
    rig.cmd("FOLLOW", "gesture", 7)
    rig.advance(CFG.lost_hold_s + 1.0)
    assert rig.m.mode == "STAY"
    actions = rig.cmd("FOLLOW", "gesture", 7)
    assert actions.locks == [LockRequest(7, "FOLLOW")]
    assert rig.m.mode == "FOLLOW"


def test_retarget_restarts_the_lost_timer(rig):
    rig.cmd("FOLLOW", "voice")
    rig.advance(CFG.lost_hold_s - 1.0)
    rig.cmd("FOLLOW", "cli", 3, dt=0.1)  # an explicit new request, the tracker is still SEARCHING
    rig.advance(CFG.lost_hold_s - 1.0)
    assert rig.m.mode == "FOLLOW"
    rig.advance(1.5)
    assert rig.m.mode == "STAY"


# ---------------------------------------------------------------- mode reporting


def test_mode_is_reported_once_per_change(rig):
    assert rig.cmd("FOLLOW", "voice").mode == "FOLLOW"
    assert rig.cmd("STAY").mode == "STAY"
    assert rig.cmd("STAY").mode is None
    assert rig.advance(1.0).mode is None
