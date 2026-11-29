"""Shared topic names, frames, states and JSON helpers for orion_follow.

Every node imports these so the message contract lives in one place.
"""

import json

SCHEMA_VERSION = 1

# Default topic names (each node exposes them as ROS parameters).
IMAGE_TOPIC = "/realsense415/image_raw_decoded"
TRACKS_TOPIC = "/orion/tracks"
ORION_COMMAND_TOPIC = "/orion/command"
ASTRONAUT_COMMAND_TOPIC = "/astronaut/command"
MODE_TOPIC = "/astronaut/mode"
LOCK_TOPIC = "/astronaut/lock"
POSITION_TOPIC = "/astronaut/position"
STATUS_TOPIC = "/astronaut/follow_status"
COME_GOAL_TOPIC = "/astronaut/come_goal"
HANDOFF_TOPIC = "/arm/handoff_request"
SCAN_TOPIC = "/scan"

# Frames.
CAMERA_FRAME = "camera_link"  # x forward, y left, z up
OPTICAL_FRAME = "camera_color_optical_frame"  # z forward, x right, y down

COMMANDS = ("FOLLOW", "STAY", "COME", "FETCH", "GIVE", "CANCEL")
COMMAND_SOURCES = ("gesture", "voice", "button", "cli")
MODES = ("IDLE", "FOLLOW", "STAY", "COME", "FETCH", "GIVE")
TRACKER_STATES = ("IDLE", "SEARCHING", "TRACKING", "COASTING", "LOST")
RANGE_SOURCES = ("none", "lidar", "depth", "monocular", "fused")


def encode(payload):
    """Serialise a schema payload, stamping the schema version."""
    return json.dumps({"v": SCHEMA_VERSION, **payload}, separators=(",", ":"))


def decode(text):
    """Parse a schema payload; raises ValueError on a wrong or missing version."""
    payload = json.loads(text)
    if payload.get("v") != SCHEMA_VERSION:
        raise ValueError(f"unsupported schema version {payload.get('v')!r}")
    return payload


def stamp_to_seconds(stamp):
    """builtin_interfaces/Time -> float seconds."""
    return stamp.sec + stamp.nanosec * 1e-9


def seconds_to_stamp(seconds, time_cls):
    """Float seconds -> builtin_interfaces/Time (pass the Time class to avoid a hard import)."""
    sec, nanosec = divmod(int(round(seconds * 1e9)), 1_000_000_000)
    return time_cls(sec=sec, nanosec=nanosec)
