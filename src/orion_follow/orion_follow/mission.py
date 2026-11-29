"""Mission state machine for the Follow! task (pure Python, no ROS).

The machine owns the mode the driving side reads on ``/astronaut/mode``. It takes four inputs:
commands (``on_command``), tracker status (``on_status``), astronaut poses (``on_pose``) and
time (``tick``). Every method returns an ``Actions`` object listing what the caller must publish:
a new mode, lock requests, a come goal and a handoff request. All times are plain float seconds
from one monotonic clock chosen by the caller, so tests need no ROS and no sleeping.

Modes: IDLE (start), FOLLOW, STAY, COME, FETCH, GIVE. Gesture retargeting, the lost-target rule
and COME completion are explained on the ``MissionMachine`` methods that implement them and in
``docs/FOLLOW_PROTOCOL.md`` section 5.6.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from orion_follow.contract import CAMERA_FRAME, COMMAND_SOURCES, COMMANDS, TRACKER_STATES

# Tracker states in which a lock is held and the astronaut is (or was a moment ago) measured.
LOCK_HELD_STATES = ("TRACKING", "COASTING")


@dataclass(frozen=True)
class MissionConfig:
    """Tunable behaviour. Defaults match config/mission.yaml."""

    debounce_s: float = 1.0  # ignore an identical command repeated within this time
    pose_fresh_s: float = 0.5  # a pose older than this (receipt time) is not "current"
    status_stale_s: float = 2.0  # a tracker status older than this counts as no status
    lost_hold_s: float = 8.0  # FOLLOW without a target for this long falls back to STAY
    come_arrive_m: float = 2.5  # COME is done when the tracker reports a range at or below this
    come_timeout_s: float = 30.0  # COME is done after this long whatever the range says


@dataclass(frozen=True)
class Command:
    command: str
    source: str = "cli"
    track_id: Optional[int] = None

    def __post_init__(self):
        if self.command not in COMMANDS:
            raise ValueError(f"unknown command {self.command!r}, expected one of {COMMANDS}")
        if self.source not in COMMAND_SOURCES:
            raise ValueError(f"unknown source {self.source!r}, expected one of {COMMAND_SOURCES}")
        if self.track_id is not None and (
            isinstance(self.track_id, bool) or not isinstance(self.track_id, int)
        ):
            raise ValueError(f"track_id must be an integer or null, got {self.track_id!r}")

    @classmethod
    def from_payload(cls, payload: dict) -> "Command":
        """Build from a decoded command schema payload; raises ValueError when invalid."""
        if "command" not in payload:
            raise ValueError("command payload has no 'command'")
        return cls(
            command=payload["command"],
            source=payload.get("source", "cli"),
            track_id=payload.get("track_id"),
        )

    def describe(self) -> str:
        track = "" if self.track_id is None else f" track {self.track_id}"
        return f"{self.command} from {self.source}{track}"


@dataclass(frozen=True)
class Status:
    """The fields of /astronaut/follow_status the machine uses."""

    state: str
    track_id: Optional[int] = None
    range_m: Optional[float] = None

    def __post_init__(self):
        if self.state not in TRACKER_STATES:
            raise ValueError(f"unknown tracker state {self.state!r}, expected one of {TRACKER_STATES}")

    @classmethod
    def from_payload(cls, payload: dict) -> "Status":
        if "state" not in payload:
            raise ValueError("status payload has no 'state'")
        return cls(
            state=payload["state"],
            track_id=payload.get("track_id"),
            range_m=payload.get("range_m"),
        )


@dataclass(frozen=True)
class Pose:
    """An astronaut position. ``stamp`` is the image time carried in the pose header."""

    x: float
    y: float
    z: float
    stamp: float
    frame_id: str = CAMERA_FRAME


@dataclass(frozen=True)
class LockRequest:
    track_id: Optional[int]
    reason: str  # FOLLOW or RELEASE


@dataclass(frozen=True)
class HandoffRequest:
    action: str  # FETCH or GIVE
    astronaut_pose: Optional[Pose]


@dataclass
class Actions:
    """What the caller must publish after one machine call, plus log lines."""

    mode: Optional[str] = None  # set when the mode changed during the call
    locks: List[LockRequest] = field(default_factory=list)
    come_goal: Optional[Pose] = None
    handoff: Optional[HandoffRequest] = None
    events: List[str] = field(default_factory=list)  # one line per transition or ignored command

    def __bool__(self):
        return bool(self.mode or self.locks or self.come_goal or self.handoff or self.events)


class MissionMachine:
    """Mode logic. Not thread safe: call it from one thread (the ROS executor)."""

    def __init__(self, config: Optional[MissionConfig] = None):
        self.config = config or MissionConfig()
        self.mode = "IDLE"
        self._pose: Optional[Pose] = None
        self._pose_rx: Optional[float] = None
        self._status: Optional[Status] = None
        self._status_rx: Optional[float] = None
        self._lock_requested = False  # we asked the tracker to lock and have not released
        self._lock_track_id: Optional[int] = None  # track_id of that request (None = tracker picks)
        self._last_handled: Dict[Tuple[str, Optional[int]], float] = {}
        self._lost_since: Optional[float] = None
        self._come_start: Optional[float] = None

    # ------------------------------------------------------------------ inputs

    def on_pose(self, pose: Pose, now: float) -> Actions:
        """Record the latest astronaut pose (the tracker only publishes while locked and fresh)."""
        self._pose = pose
        self._pose_rx = now
        actions = Actions()
        self._evaluate(now, actions)
        return actions

    def on_status(self, status: Status, now: float) -> Actions:
        """Record tracker status; may finish COME (arrival) or end a lost FOLLOW."""
        self._status = status
        self._status_rx = now
        actions = Actions()
        self._evaluate(now, actions)
        return actions

    def tick(self, now: float) -> Actions:
        """Apply timeouts: COME timeout and the lost-target fallback."""
        actions = Actions()
        self._evaluate(now, actions)
        return actions

    def on_command(self, cmd: Command, now: float) -> Actions:
        """Apply one command from /orion/command or /astronaut/command."""
        actions = Actions()
        key = (cmd.command, cmd.track_id)
        last = self._last_handled.get(key)
        if last is not None and now - last < self.config.debounce_s:
            actions.events.append(
                f"ignored {cmd.describe()}: identical command {now - last:.2f} s ago "
                f"(debounce {self.config.debounce_s:g} s)"
            )
            return actions

        handlers = {
            "FOLLOW": self._cmd_follow,
            "STAY": self._cmd_stay,
            "COME": self._cmd_come,
            "FETCH": self._cmd_handoff,
            "GIVE": self._cmd_handoff,
            "CANCEL": self._cmd_cancel,
        }
        # Only commands the machine acted on (or deliberately treated as already done) start the
        # debounce window. A command rejected for a missing precondition does not, so the
        # astronaut can repeat it as soon as the precondition holds.
        if handlers[cmd.command](cmd, now, actions):
            self._last_handled[key] = now
        self._evaluate(now, actions)
        return actions

    # ---------------------------------------------------------------- commands

    def _cmd_follow(self, cmd: Command, now: float, actions: Actions) -> bool:
        """FOLLOW: lock on the astronaut and set mode FOLLOW.

        Retargeting rule (conservative, so a judge or bystander who waves cannot steal the lock):

        * While the tracker holds a lock (TRACKING or COASTING), a gesture FOLLOW for any other
          track is ignored, in every mode. Judges and spectators walk with the astronaut (Q22).
        * A gesture for the track already locked, or a FOLLOW with no track, is a repeat: ignored in
          FOLLOW, and in another mode (for example STAY) it resumes FOLLOW on the existing lock
          without a new lock request, so the tracker is not asked to re-pick a person.
        * A FOLLOW from voice, button or CLI that names a different track is an operator decision and
          does retarget. To switch target with gestures only, send CANCEL first.
        * While the tracker is still SEARCHING for the requested lock, or has lost it, any new FOLLOW
          retargets: this is how the astronaut re-beckons after a loss, and Orion's track ids change.
        """
        tid = cmd.track_id
        state = self._fresh_state(now)
        held = self._lock_requested and state in LOCK_HELD_STATES
        pending = self._lock_requested and state == "SEARCHING"

        if held or pending:
            known = {self._lock_track_id}
            if held and self._status.track_id is not None:
                known.add(self._status.track_id)
            known.discard(None)
            if tid is None or tid in known:
                if self.mode == "FOLLOW":
                    actions.events.append(f"ignored {cmd.describe()}: already following")
                else:
                    self._set_mode("FOLLOW", f"{cmd.describe()}, keeping the existing lock", now, actions)
                return True
            if held and cmd.source == "gesture":
                actions.events.append(
                    f"ignored {cmd.describe()}: the lock is held on "
                    f"{self._describe_target(known)}, a gesture does not retarget"
                )
                return False

        self._lock_requested = True
        self._lock_track_id = tid
        self._lost_since = None
        actions.locks.append(LockRequest(tid, "FOLLOW"))
        if self.mode == "FOLLOW":
            actions.events.append(f"lock request for {self._describe_target({tid})}: {cmd.describe()}")
        else:
            self._set_mode("FOLLOW", cmd.describe(), now, actions)
        return True

    def _cmd_stay(self, cmd: Command, now: float, actions: Actions) -> bool:
        """STAY: hold still. The lock is kept so COME, FETCH, GIVE and a later FOLLOW still work."""
        if self.mode == "STAY":
            actions.events.append(f"ignored {cmd.describe()}: already STAY")
        else:
            self._set_mode("STAY", cmd.describe(), now, actions)
        return True

    def _cmd_come(self, cmd: Command, now: float, actions: Actions) -> bool:
        """COME: publish one come goal at the last fresh pose and set mode COME.

        Needs a pose received within ``pose_fresh_s``. The tracker publishes poses only while it
        holds a lock and the measurement is fresh, so this is the same as "status TRACKING".
        Without one the command is rejected and nothing else changes: the machine does not start
        a lock on whoever is in view, because that could send the rover to a bystander.
        """
        pose = self._fresh_pose(now)
        if pose is None:
            age = "no pose yet" if self._pose_rx is None else f"last pose {now - self._pose_rx:.1f} s old"
            actions.events.append(
                f"rejected {cmd.describe()}: no fresh astronaut pose ({age}); send FOLLOW first"
            )
            return False
        actions.come_goal = pose
        self._come_start = now
        if self.mode == "COME":
            actions.events.append(f"new come goal: {cmd.describe()}")
        else:
            self._set_mode("COME", cmd.describe(), now, actions)
        return True

    def _cmd_handoff(self, cmd: Command, now: float, actions: Actions) -> bool:
        """FETCH / GIVE: publish a handoff request and hold the mode until the next command.

        The request carries the astronaut pose if it is fresh, else null (the schema allows null).
        There is no completion topic from the arm side, so the mode ends only on the next command.
        """
        pose = self._fresh_pose(now)
        actions.handoff = HandoffRequest(cmd.command, pose)
        where = "no fresh pose, sending null" if pose is None else "with the current astronaut pose"
        if self.mode == cmd.command:
            actions.events.append(f"new handoff request: {cmd.describe()} ({where})")
        else:
            self._set_mode(cmd.command, f"{cmd.describe()} ({where})", now, actions)
        return True

    def _cmd_cancel(self, cmd: Command, now: float, actions: Actions) -> bool:
        """CANCEL: release the lock and go to IDLE. Always sent, even from IDLE."""
        self._release(actions)
        if self.mode == "IDLE":
            actions.events.append(f"{cmd.describe()}: already IDLE, lock released")
        else:
            self._set_mode("IDLE", f"{cmd.describe()}, lock released", now, actions)
        return True

    # ------------------------------------------------------------- time driven

    def _evaluate(self, now: float, actions: Actions) -> None:
        self._check_come(now, actions)
        self._check_lost(now, actions)

    def _check_come(self, now: float, actions: Actions) -> None:
        """End COME on arrival or timeout, returning to STAY.

        Tim's side has no completion topic, so two signals are used. Arrival: a tracker status
        received after the COME started reports TRACKING with ``range_m <= come_arrive_m`` (the
        rover drives to a goal 2 m short of the astronaut, so the range closes to about 2 m).
        Timeout: ``come_timeout_s`` after the goal was published, whatever the tracker says.
        """
        if self.mode != "COME":
            return
        cfg = self.config
        status = self._status
        if (
            status is not None
            and self._status_rx is not None
            and self._status_rx > self._come_start
            and status.state == "TRACKING"
            and status.range_m is not None
            and status.range_m <= cfg.come_arrive_m
        ):
            self._set_mode(
                "STAY", f"COME arrived: range {status.range_m:.2f} m <= {cfg.come_arrive_m:g} m", now, actions
            )
        elif now - self._come_start >= cfg.come_timeout_s:
            self._set_mode("STAY", f"COME timed out after {cfg.come_timeout_s:g} s", now, actions)

    def _check_lost(self, now: float, actions: Actions) -> None:
        """Drop FOLLOW to STAY when the target has been unavailable for ``lost_hold_s``.

        The target is unavailable when there is no fresh pose and the tracker status is not
        TRACKING or COASTING (or is missing or stale). While it is unavailable the mode stays
        FOLLOW: Tim's side stops by itself after 2 s without poses and resumes by itself if the
        tracker re-acquires the astronaut within ``lost_hold_s``. After that the machine gives up,
        releases the lock (so the tracker cannot later pick up a bystander) and holds in STAY until
        the astronaut re-beckons or sends FOLLOW.
        """
        if self.mode != "FOLLOW":
            self._lost_since = None
            return
        unavailable = self._fresh_pose(now) is None and self._fresh_state(now) not in LOCK_HELD_STATES
        if not unavailable:
            self._lost_since = None
            return
        if self._lost_since is None:
            self._lost_since = now
        if now - self._lost_since >= self.config.lost_hold_s:
            self._release(actions)
            self._set_mode(
                "STAY",
                f"target lost for {now - self._lost_since:.1f} s, lock released, waiting for FOLLOW",
                now,
                actions,
            )

    # ----------------------------------------------------------------- helpers

    def _set_mode(self, new: str, reason: str, now: float, actions: Actions) -> None:
        old = self.mode
        if new == old:
            return
        self.mode = new
        actions.mode = new
        actions.events.append(f"mode {old} -> {new}: {reason}")
        if new != "COME":
            self._come_start = None
        self._lost_since = None

    def _release(self, actions: Actions) -> None:
        self._lock_requested = False
        self._lock_track_id = None
        actions.locks.append(LockRequest(None, "RELEASE"))

    def _fresh_pose(self, now: float) -> Optional[Pose]:
        if self._pose is None or now - self._pose_rx > self.config.pose_fresh_s:
            return None
        return self._pose

    def _fresh_state(self, now: float) -> Optional[str]:
        """Tracker state, or None when no status arrived within ``status_stale_s``."""
        if self._status is None or now - self._status_rx > self.config.status_stale_s:
            return None
        return self._status.state

    @staticmethod
    def _describe_target(ids) -> str:
        named = sorted(i for i in ids if i is not None)
        return "track " + "/".join(str(i) for i in named) if named else "the most central person"
