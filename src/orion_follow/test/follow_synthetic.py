"""Synthetic people for the tracker tests: camera_link positions -> Orion track dicts and /scan.

Shared by the pure-Python tests and the ROS integration test. Not a test module itself.
"""

import math

import numpy as np

from orion_follow.geometry import Intrinsics

WIDTH, HEIGHT = 640, 480

# Person model, all heights relative to the camera, metres.
SHOULDER_HALF_WIDTH = 0.17
HIP_HALF_WIDTH = 0.17
HEAD_ABOVE_TORSO = 0.75
FEET_BELOW_TORSO = 1.0
BOX_HALF_WIDTH = 0.30


def default_intrinsics():
    return Intrinsics.from_fov(WIDTH, HEIGHT)


def project(intr, point):
    """camera_link point (x fwd, y left, z up) -> pixel (u, v)."""
    x, y, z = point
    return intr.cx + intr.fx * (-y) / x, intr.cy + intr.fy * (-z) / x


def make_track(
    intr,
    track_id,
    x,
    y,
    z=0.0,
    torso_length=0.5,
    noise_px=0.0,
    rng=None,
    conf=0.9,
):
    """An Orion track for a person whose torso centre is at (x, y, z) in camera_link.

    The torso is torso_length long (shoulders above hips). noise_px adds Gaussian pixel
    noise to every keypoint using rng.
    """
    half = torso_length / 2.0
    pts = {
        5: (x, y + SHOULDER_HALF_WIDTH, z + half),
        6: (x, y - SHOULDER_HALF_WIDTH, z + half),
        11: (x, y + HIP_HALF_WIDTH, z - half),
        12: (x, y - HIP_HALF_WIDTH, z - half),
    }
    kps = [[0.0, 0.0, 0.0] for _ in range(17)]
    for idx, p in pts.items():
        u, v = project(intr, p)
        if noise_px and rng is not None:
            u += rng.normal(0.0, noise_px)
            v += rng.normal(0.0, noise_px)
        kps[idx] = [u, v, conf]
    u1, v1 = project(intr, (x, y + BOX_HALF_WIDTH, z + HEAD_ABOVE_TORSO))
    u2, v2 = project(intr, (x, y - BOX_HALF_WIDTH, z - FEET_BELOW_TORSO))
    return {
        "id": track_id,
        "box": [u1, v1, u2, v2],
        "score": 0.9,
        "keypoints": kps,
        "gesture_score": 0.0,
        "gesture_active": False,
    }


def torso_polygon_depth_frame(intr, track, z_forward, scale=0.001, dtype=np.uint16, fill=1.0):
    """A depth image with a plane at z_forward metres over the track's box, 0 elsewhere."""
    data = np.zeros((intr.height, intr.width), dtype=dtype)
    x1, y1, x2, y2 = (int(round(v)) for v in track["box"])
    x1, y1 = max(x1, 0), max(y1, 0)
    x2, y2 = min(x2, intr.width), min(y2, intr.height)
    value = z_forward / scale if dtype == np.uint16 else z_forward
    block = np.full((y2 - y1, x2 - x1), value, dtype=dtype)
    if fill < 1.0:
        keep = np.random.default_rng(0).random(block.shape) < fill
        block = np.where(keep, block, 0).astype(dtype)
    data[y1:y2, x1:x2] = block
    return data


def scan_of_people(people, laser_xy, n=360, range_max=20.0, leg_radius=0.06, leg_offset=0.10):
    """A full-circle scan in a laser frame that is translated from camera_link by laser_xy.

    people: iterable of (x, y) torso positions in camera_link. Each person is two shins
    (circles of leg_radius, leg_offset left and right of the torso position).
    Returns (ranges, angle_min, angle_increment) in the laser frame (same orientation as
    camera_link).
    """
    angles = -math.pi + (2.0 * math.pi / n) * np.arange(n)
    ranges = np.full(n, np.inf)
    centres = []
    for px, py in people:
        for side in (-1.0, 1.0):
            centres.append((px - laser_xy[0], py + side * leg_offset - laser_xy[1]))
    for cx, cy in centres:
        for i, a in enumerate(angles):
            d = np.array([math.cos(a), math.sin(a)])
            b = d[0] * cx + d[1] * cy
            disc = b * b - (cx * cx + cy * cy - leg_radius ** 2)
            if disc < 0.0 or b <= 0.0:
                continue
            t = b - math.sqrt(disc)
            if 0.0 < t < ranges[i]:
                ranges[i] = t
    ranges[ranges > range_max] = np.inf
    return ranges, angles[0], 2.0 * math.pi / n
