"""Range sources and health-gated fusion for the follow tracker (pure numpy, no ROS).

Every source reports the horizontal range of the astronaut's torso from the colour imager,
measured in the camera_link x-y plane, with a one-sigma in metres:

  * monocular: from the torso length (shoulder to hip) or the full body height in pixels
  * lidar:     nearest consistent /scan cluster inside the person's bearing gate
  * depth:     median of aligned depth over the torso polygon

Stereo depth and monocular size give the forward (optical z) distance; that is converted
with r = z / cos(bearing). The lidar gives r directly.

See docs/RANGE_SENSING.md for the reasoning behind the numbers.
"""

from dataclasses import dataclass
import itertools
import math

import numpy as np

from .geometry import (
    forward_to_horizontal_range,
    horizontal_range_to_forward,
    polygon_mask,
    torso_polygon,
)


@dataclass
class RangeParams:
    # Source-independent health limits.
    range_min_m: float = 0.3
    range_max_m: float = 15.0
    max_sigma_m: float = 2.0  # a source worse than this is not healthy enough to use
    agree_sigmas: float = 3.0  # sources further apart than this many sigma disagree
    keypoint_conf_min: float = 0.3

    # Monocular.
    torso_length_m: float = 0.5  # shoulder-joint to hip-joint prior
    torso_sigma_rel: float = 0.08  # spread of that prior over people, before self-calibration
    torso_sigma_rel_calibrated: float = 0.03
    height_m: float = 1.75  # full body height prior
    height_sigma_rel: float = 0.05
    keypoint_sigma_px: float = 2.0
    box_sigma_px: float = 4.0
    mono_min_torso_px: float = 12.0
    mono_min_height_px: float = 40.0
    mono_min_box_aspect: float = 1.8  # a standing person's box is much taller than wide
    calib_samples: int = 10  # reference ranges collected at lock before the torso is trusted
    calib_max_sigma_m: float = 0.10  # only references at least this good calibrate
    calib_min_torso_px: float = 25.0
    calib_torso_min_m: float = 0.30
    calib_torso_max_m: float = 0.80

    # Lidar.
    lidar_sigma_m: float = 0.05
    lidar_far_m: float = 8.0  # beyond this a single return is accepted but flagged (sigma x3)
    lidar_far_sigma_m: float = 0.15
    lidar_min_points: int = 2
    lidar_cluster_gap_m: float = 0.25
    lidar_max_cluster_m: float = 0.8  # wider than a person: a wall or a vehicle
    lidar_min_half_width_m: float = 0.15  # floor on the person's half width at the point's range
    lidar_parallax_m: float = 0.10  # margin for mount error and the camera-lidar offset
    lidar_bearing_margin_deg: float = 1.5  # margin for mount yaw error
    lidar_prior_window_m: float = 0.75  # range window around the prior is max(this, rel * prior)
    lidar_prior_window_rel: float = 0.20
    lidar_surface_offset_m: float = 0.07  # guess, not measured: shin/torso surface to torso centre

    # Depth.
    depth_baseline_m: float = 0.055  # D415 stereo baseline
    depth_subpixel: float = 0.08  # Intel's plotted subpixel value for a textured target
    depth_min_valid_fraction: float = 0.30
    depth_outlier_m: float = 0.5
    depth_sigma_min_m: float = 0.03
    depth_polygon_shrink: float = 0.7
    depth_min_m: float = 0.2
    depth_min_pixels: int = 12


@dataclass(frozen=True)
class RangeMeasurement:
    source: str  # "lidar", "depth" or "monocular"
    range_m: float  # horizontal range from the colour imager
    sigma_m: float
    basis: str = ""  # which cue produced it, e.g. "torso", "height", "cluster:3"


@dataclass(frozen=True)
class FusedRange:
    range_m: float
    sigma_m: float
    source: str  # "lidar", "depth", "monocular" or "fused"
    used: tuple  # sources inside the chosen group
    disagree: bool  # some source was outside the chosen group (nearer group taken)
    measurements: tuple


# ------------------------------------------------------------------ monocular


class TorsoCalibrator:
    """Learns the astronaut's real shoulder-to-hip length at lock from a better range source."""

    def __init__(self, params):
        self._p = params
        self._samples = []
        self._length = None

    def reset(self):
        self._samples = []
        self._length = None

    @property
    def calibrated(self):
        return self._length is not None

    @property
    def length_m(self):
        return self._length if self._length is not None else self._p.torso_length_m

    def add(self, reference, geometry):
        """Feed one frame: a lidar or depth measurement and the same frame's torso geometry."""
        if self.calibrated or reference is None or geometry.torso_norm is None:
            return
        p = self._p
        if reference.source not in ("lidar", "depth") or reference.sigma_m > p.calib_max_sigma_m:
            return
        if geometry.torso_px is None or geometry.torso_px < p.calib_min_torso_px:
            return
        z = horizontal_range_to_forward(reference.range_m, geometry.bearing)
        length = z * geometry.torso_norm
        if not (p.calib_torso_min_m <= length <= p.calib_torso_max_m):
            return
        self._samples.append(length)
        if len(self._samples) >= p.calib_samples:
            self._length = float(np.median(self._samples))


def monocular_range(geometry, params, torso_length_m=None, calibrated=False):
    """Range from person size. Prefers the torso; falls back to full body height."""
    p = params
    torso = p.torso_length_m if torso_length_m is None else torso_length_m
    if geometry.torso_norm is not None and geometry.torso_px >= p.mono_min_torso_px:
        z = torso / geometry.torso_norm
        rel_prior = p.torso_sigma_rel_calibrated if calibrated else p.torso_sigma_rel
        rel_pixels = math.sqrt(2.0) * p.keypoint_sigma_px / geometry.torso_px
        return _mono(z, geometry.bearing, math.hypot(rel_prior, rel_pixels), "torso")
    if (
        not geometry.clipped
        and geometry.height_px >= p.mono_min_height_px
        and geometry.box_aspect >= p.mono_min_box_aspect
    ):
        z = p.height_m / geometry.height_norm
        rel_pixels = math.sqrt(2.0) * p.box_sigma_px / geometry.height_px
        return _mono(z, geometry.bearing, math.hypot(p.height_sigma_rel, rel_pixels), "height")
    return None


def _mono(z, bearing, rel_sigma, basis):
    r = forward_to_horizontal_range(z, bearing)
    return RangeMeasurement("monocular", r, r * rel_sigma, basis)


# ---------------------------------------------------------------------- lidar


def lidar_range(points_xy, geometry, params, prior_range=None, origin_xy=(0.0, 0.0)):
    """Nearest consistent scan cluster inside the person's bearing gate.

    points_xy: (N, 2) scan points already transformed into camera_link.
    origin_xy: where the ray starts in camera_link (the colour imager).
    The gate is the person's angular half width (from the box) plus a parallax and a
    yaw margin, with a floor, applied at each point's own range, plus a range window
    around the prior (the filter's predicted range, else monocular) when there is one.
    """
    p = params
    if points_xy is None or len(points_xy) == 0:
        return None
    rel = np.asarray(points_xy, dtype=float) - np.asarray(origin_xy, dtype=float)
    r = np.hypot(rel[:, 0], rel[:, 1])
    phi = np.arctan2(rel[:, 1], rel[:, 0])
    dphi = (phi - geometry.bearing + math.pi) % (2.0 * math.pi) - math.pi
    lateral = r * np.sin(dphi)
    forward = r * np.cos(dphi)
    margin_tan = math.tan(math.radians(p.lidar_bearing_margin_deg))
    allowed = (
        np.maximum(r * math.tan(geometry.half_width_angle), p.lidar_min_half_width_m)
        + p.lidar_parallax_m
        + r * margin_tan
    )
    # Cluster everything near the ray (the gate widened by one cluster width) so that a wall
    # that only clips the gate is still seen as a wall; the gate then picks the clusters.
    near = (forward > 0.0) & (np.abs(lateral) <= allowed + p.lidar_max_cluster_m)
    near &= (r >= p.range_min_m) & (r <= p.range_max_m)
    if prior_range is not None:
        window = max(p.lidar_prior_window_m, p.lidar_prior_window_rel * prior_range)
        near &= np.abs(r - prior_range) <= window
    if not np.any(near):
        return None
    idx = np.nonzero(near)[0]
    idx = idx[np.argsort(phi[idx])]
    pts = rel[idx]
    rng = r[idx]
    in_gate = np.abs(lateral[idx]) <= allowed[idx]

    clusters = []
    start = 0
    for i in range(1, len(idx) + 1):
        if i == len(idx) or np.hypot(*(pts[i] - pts[i - 1])) > p.lidar_cluster_gap_m:
            clusters.append(np.arange(start, i))
            start = i
    best = None
    for members in clusters:
        gated = members[in_gate[members]]
        n = len(gated)
        if n == 0:
            continue
        median_r = float(np.median(rng[gated]))
        if n < p.lidar_min_points and median_r <= p.lidar_far_m:
            continue
        extent = float(np.hypot(*(pts[members].max(axis=0) - pts[members].min(axis=0))))
        if extent > p.lidar_max_cluster_m:
            continue
        if best is None or median_r < best[0]:
            best = (median_r, n)
    if best is None:
        return None
    median_r, n = best
    sigma = p.lidar_far_sigma_m if (n < p.lidar_min_points) else p.lidar_sigma_m
    return RangeMeasurement("lidar", median_r + p.lidar_surface_offset_m, sigma, f"cluster:{n}")


# ---------------------------------------------------------------------- depth


@dataclass(frozen=True)
class DepthFrame:
    """One depth image aligned to colour. data is raw (uint16 mm or float32 m) times scale."""

    stamp: float
    data: np.ndarray
    scale: float  # 0.001 for 16UC1 millimetres, 1.0 for 32FC1 metres


def depth_range(frame, geometry, box, keypoints, intr, params):
    """Median depth over the torso polygon, converted to horizontal range."""
    p = params
    h, w = frame.data.shape[:2]
    sx = w / intr.width
    sy = h / intr.height
    poly = torso_polygon(
        box, keypoints, p.keypoint_conf_min, p.depth_polygon_shrink, intr.width, intr.height
    )
    poly = poly * np.array([sx, sy])
    x0 = max(int(math.floor(poly[:, 0].min())), 0)
    x1 = min(int(math.ceil(poly[:, 0].max())), w)
    y0 = max(int(math.floor(poly[:, 1].min())), 0)
    y1 = min(int(math.ceil(poly[:, 1].max())), h)
    if x1 <= x0 or y1 <= y0:
        return None
    mask = polygon_mask(poly, x0, y0, x1, y1)
    total = int(mask.sum())
    if total == 0:
        return None
    values = frame.data[y0:y1, x0:x1][mask].astype(np.float64) * frame.scale
    valid = np.isfinite(values) & (values >= p.depth_min_m) & (values <= p.range_max_m)
    n_valid = int(valid.sum())
    if n_valid < p.depth_min_pixels or n_valid / total < p.depth_min_valid_fraction:
        return None
    values = values[valid]
    med = float(np.median(values))
    inliers = values[np.abs(values - med) <= p.depth_outlier_m]
    if len(inliers) < p.depth_min_pixels:
        return None
    z = float(np.median(inliers))
    sigma = max(p.depth_sigma_min_m, z * z * p.depth_subpixel / (intr.fx * p.depth_baseline_m))
    r = forward_to_horizontal_range(z, geometry.bearing)
    return RangeMeasurement("depth", r, sigma * r / z, f"valid:{n_valid / total:.2f}")


# --------------------------------------------------------------------- fusion


def _agree(a, b, k):
    return abs(a.range_m - b.range_m) <= k * math.hypot(a.sigma_m, b.sigma_m)


def _combine(group):
    w = np.array([1.0 / (m.sigma_m ** 2) for m in group])
    r = np.array([m.range_m for m in group])
    return float(np.sum(w * r) / np.sum(w)), float(1.0 / math.sqrt(np.sum(w)))


def fuse(measurements, params):
    """Health-gated inverse-variance fusion.

    Health gate: a measurement outside [range_min, range_max] or with sigma above
    max_sigma_m is dropped. Of the rest, the maximal groups whose members all agree
    pairwise within agree_sigmas are fused by inverse variance. When more than one group
    exists the sources disagree: the nearer group is taken for safety, its sigma is
    widened to cover the gap, and the result is marked disagree. The result's source is
    "fused" when a group has several members, else the single source's name.
    """
    p = params
    ms = [
        m
        for m in measurements
        if m is not None
        and p.range_min_m <= m.range_m <= p.range_max_m
        and 0.0 < m.sigma_m <= p.max_sigma_m
    ]
    if not ms:
        return None
    n = len(ms)
    groups = []
    for size in range(n, 0, -1):
        for combo in itertools.combinations(range(n), size):
            if any(set(combo) <= set(g) for g in groups):
                continue
            if all(_agree(ms[i], ms[j], p.agree_sigmas) for i, j in itertools.combinations(combo, 2)):
                groups.append(combo)
    fused = []
    for g in groups:
        members = [ms[i] for i in g]
        r, s = _combine(members)
        fused.append((r, s, g))
    r, s, g = min(fused, key=lambda t: (t[0], t[1]))
    disagree = len(g) < n
    if disagree:
        gap = max(abs(ms[i].range_m - r) for i in range(n) if i not in g)
        s = max(s, gap / p.agree_sigmas)
    used = tuple(ms[i].source for i in g)
    source = "fused" if len(g) > 1 else used[0]
    return FusedRange(r, s, source, used, disagree, tuple(ms))
