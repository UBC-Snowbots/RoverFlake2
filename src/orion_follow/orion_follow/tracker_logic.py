"""Astronaut tracker state machine, without ROS (pure Python + numpy).

tracker_node.py feeds it parsed messages and publishes what it returns, so every rule below
can be tested with synthetic tracks.

States (contract.TRACKER_STATES):
  IDLE      no lock requested
  SEARCHING a lock is active but the target is not currently acquired: either it was never
            acquired yet, or it has been missing for longer than coast_s
  TRACKING  a measurement newer than fresh_s exists
  COASTING  the target has been missing for fresh_s .. coast_s; the filter predicts
  LOST      missing for longer than lost_s (or never acquired within search_timeout_s);
            waits for a new lock
"""

from dataclasses import dataclass, replace
import copy
import math

import numpy as np

from .geometry import Intrinsics, analyse_person
from .kalman import CHI2_2DOF_99, ConstantVelocityKalman, polar_covariance
from .range_fusion import (
    RangeParams,
    TorsoCalibrator,
    depth_range,
    fuse,
    lidar_range,
    monocular_range,
)

IDLE, SEARCHING, TRACKING, COASTING, LOST = "IDLE", "SEARCHING", "TRACKING", "COASTING", "LOST"


@dataclass
class TrackerParams:
    fresh_s: float = 0.3  # a pose is published only while the latest measurement is younger
    coast_s: float = 1.0  # missing up to here is COASTING, then SEARCHING
    lost_s: float = 3.0  # missing longer than this is LOST
    search_timeout_s: float = 10.0  # a lock that never acquires its target becomes LOST
    max_rate_hz: float = 15.0
    accel_sigma: float = 1.5  # m/s^2, process noise of the constant-velocity filter
    bearing_sigma_px: float = 2.0  # pixel noise of the torso point
    gate_chi2: float = CHI2_2DOF_99
    reinit_after_rejects: int = 3  # consecutive gate failures of the locked track before re-init
    reassoc_gate_m: float = 0.8  # re-association radius around the predicted position
    reassoc_speed_mps: float = 1.0  # radius growth per second of missing time
    hfov_deg: float = 69.4  # D415 colour, datasheet Table 3-18 (see geometry.py)
    vfov_deg: float = 42.5
    color_offset_y: float = 0.015  # colour imager is this far left of camera_link
    scan_max_skew_s: float = 0.4  # scan and image stamps further apart than this are not paired
    depth_max_skew_s: float = 0.15
    lidar_motion_sigma_mps: float = 0.5  # sigma growth per second of scan/image time skew


@dataclass(frozen=True)
class Measurement:
    track_id: int
    stamp: float
    xy: np.ndarray  # camera_link
    elevation: float
    range_m: float
    sigma_m: float
    source: str
    bearing: float
    R: np.ndarray
    disagree: bool


@dataclass(frozen=True)
class PoseOutput:
    stamp: float
    x: float
    y: float
    z: float
    track_id: int


class FollowTracker:
    def __init__(self, params=None, range_params=None):
        self.p = params or TrackerParams()
        self.rp = range_params or RangeParams()
        self._kf = ConstantVelocityKalman(self.p.accel_sigma)
        self._calibrator = TorsoCalibrator(self.rp)
        self._camera_info = None  # (k, width, height)
        self._intr_cache = {}
        self._scans = []  # (stamp, points_xy), newest last
        self._depths = []
        self._mode = None
        self._reset_lock()
        self.state = IDLE
        self.disagree_count = 0  # frames where the sources disagreed and the nearer was taken

    # ---------------------------------------------------------------- inputs

    def set_camera_info(self, k, width, height):
        self._camera_info = (tuple(k), int(width), int(height))
        self._intr_cache.clear()

    def add_scan(self, stamp, points_xy):
        """points_xy: (N, 2) scan returns already transformed into camera_link."""
        self._scans.append((float(stamp), np.asarray(points_xy, dtype=float)))
        del self._scans[:-12]

    def add_depth(self, frame):
        self._depths.append(frame)
        del self._depths[:-6]

    def on_lock(self, now, track_id, reason):
        if reason == "RELEASE":
            self._release()
            return
        holding = self._kf.initialized and self.state in (TRACKING, COASTING, SEARCHING)
        if holding and (track_id is None or track_id == self._target_id):
            return  # repeated lock for the person already followed: keep the filter
        self._reset_lock()
        self._target_id = track_id
        self._lock_time = float(now)
        self.state = SEARCHING

    def on_mode(self, mode):
        previous = self._mode
        self._mode = mode
        if mode == "IDLE" and previous not in (None, "IDLE"):
            self._release()

    # ---------------------------------------------------------------- per frame

    def on_tracks(self, now, stamp, width, height, tracks):
        """One /orion/tracks message. Returns a PoseOutput to publish, or None."""
        self._advance(now)
        if self.state in (IDLE, LOST):
            return None
        intr = self._intrinsics(width, height)
        by_id = {t["id"]: t for t in tracks}
        meas = None
        forced = False
        if self._target_id is None:
            meas = self._acquire_central(stamp, tracks, intr)
        elif self._target_id in by_id:
            meas = self._measure(by_id[self._target_id], stamp, intr, calibrate=True)
            self._known_ids = set(by_id) - {self._target_id}
        elif self._kf.initialized:
            meas = self._reassociate(stamp, tracks, intr)
            forced = meas is not None
        if meas is None:
            return None
        if not self._accept(meas, forced):
            return None
        self._last_meas = meas
        self._last_meas_stamp = meas.stamp
        self._advance(now)
        return self._pose_if_due(now, meas)

    def tick(self, now):
        self._advance(now)

    # ---------------------------------------------------------------- output

    def status(self, now):
        """follow_status payload (without the schema version, which encode() adds)."""
        self._advance(now)
        out = {
            "stamp": float(now),
            "state": self.state,
            "track_id": None,
            "range_m": None,
            "range_sigma_m": None,
            "range_source": "none",
            "bearing_rad": None,
            "age_s": None,
        }
        if self.state == IDLE or self.state == LOST:
            return out
        out["track_id"] = self._target_id
        if not self._kf.initialized:
            return out
        kf = copy.deepcopy(self._kf)
        kf.predict(now)
        ox, oy = 0.0, self.p.color_offset_y
        x, y = kf.position
        out["bearing_rad"] = math.atan2(y - oy, x - ox)
        out["age_s"] = max(now - self._last_meas_stamp, 0.0)
        if self.state in (TRACKING, COASTING):
            out["range_m"] = math.hypot(x - ox, y - oy)
            out["range_sigma_m"] = kf.radial_sigma()
            out["range_source"] = self._last_meas.source
        return out

    # ---------------------------------------------------------------- internals

    def _reset_lock(self):
        self._kf = ConstantVelocityKalman(self.p.accel_sigma)
        self._calibrator.reset()
        self._target_id = None
        self._known_ids = set()
        self._last_meas = None
        self._last_meas_stamp = None
        self._last_pub_stamp = None
        self._rejects = 0
        self._lock_time = None

    def _release(self):
        self._reset_lock()
        self.state = IDLE

    def _advance(self, now):
        """Time-driven transitions."""
        if self.state in (IDLE, LOST):
            return
        if self._last_meas_stamp is None:
            if now - self._lock_time > self.p.search_timeout_s:
                self._reset_lock()
                self.state = LOST
            return
        age = now - self._last_meas_stamp
        if age < self.p.fresh_s:
            self.state = TRACKING
        elif age <= self.p.coast_s:
            self.state = COASTING
        elif age <= self.p.lost_s:
            self.state = SEARCHING
        else:
            self._reset_lock()
            self.state = LOST

    def _intrinsics(self, width, height):
        key = (width, height)
        if key not in self._intr_cache:
            intr = None
            if self._camera_info is not None:
                k, cw, ch = self._camera_info
                intr = Intrinsics.from_camera_info(k, cw, ch)
                if intr is not None:
                    intr = intr.scaled(width, height)
            if intr is None:
                intr = Intrinsics.from_fov(width, height, self.p.hfov_deg, self.p.vfov_deg)
            self._intr_cache[key] = intr
        return self._intr_cache[key]

    def _nearest(self, items, stamp, key, max_skew):
        best = None
        for item in items:
            skew = abs(key(item) - stamp)
            if skew <= max_skew and (best is None or skew < best[0]):
                best = (skew, item)
        return best

    def _measure(self, track, stamp, intr, calibrate=False):
        """Range + bearing of one detection as a Measurement, or None when no source has range."""
        rp = self.rp
        box = track["box"]
        kps = track.get("keypoints") or []
        g = analyse_person(box, kps, intr, rp.keypoint_conf_min)
        mono = monocular_range(g, rp, self._calibrator.length_m, self._calibrator.calibrated)

        origin = (0.0, self.p.color_offset_y)
        prior = None
        if self._kf.initialized and self._target_id == track["id"]:
            kf = copy.deepcopy(self._kf)
            kf.predict(stamp)
            prior = math.hypot(kf.x[0] - origin[0], kf.x[1] - origin[1])
        elif mono is not None:
            prior = mono.range_m

        lidar = None
        scan = self._nearest(self._scans, stamp, lambda s: s[0], self.p.scan_max_skew_s)
        if scan is not None:
            skew, (_, points) = scan
            lidar = lidar_range(points, g, rp, prior, origin)
            if lidar is not None:
                sigma = math.hypot(lidar.sigma_m, self.p.lidar_motion_sigma_mps * skew)
                lidar = replace(lidar, sigma_m=sigma)

        depth = None
        frame = self._nearest(self._depths, stamp, lambda d: d.stamp, self.p.depth_max_skew_s)
        if frame is not None:
            depth = depth_range(frame[1], g, box, kps, intr, rp)

        fused = fuse([lidar, depth, mono], rp)
        if fused is None:
            return None
        if fused.disagree:
            self.disagree_count += 1
        if calibrate:
            refs = [m for m in (lidar, depth) if m is not None]
            if refs:
                self._calibrator.add(min(refs, key=lambda m: m.sigma_m), g)

        r = fused.range_m
        xy = np.array([origin[0] + r * math.cos(g.bearing), origin[1] + r * math.sin(g.bearing)])
        R = polar_covariance(r, g.bearing, fused.sigma_m, self.p.bearing_sigma_px / intr.fx)
        return Measurement(
            track_id=track["id"],
            stamp=stamp,
            xy=xy,
            elevation=g.elevation,
            range_m=r,
            sigma_m=fused.sigma_m,
            source=fused.source,
            bearing=g.bearing,
            R=R,
            disagree=fused.disagree,
        )

    def _acquire_central(self, stamp, tracks, intr):
        """Null lock: the person closest to the image centre who has a valid range."""
        best = None
        for t in tracks:
            m = self._measure(t, stamp, intr)
            if m is None:
                continue
            if best is None or abs(m.bearing) < abs(best.bearing):
                best = m
        if best is None:
            return None
        self._target_id = best.track_id
        self._known_ids = {t["id"] for t in tracks} - {best.track_id}
        # Measure again as the target so the torso calibration starts with this frame.
        by_id = {t["id"]: t for t in tracks}
        return self._measure(by_id[best.track_id], stamp, intr, calibrate=True) or best

    def _reassociate(self, stamp, tracks, intr):
        """The locked id vanished: adopt a NEW track near the predicted position."""
        kf = copy.deepcopy(self._kf)
        kf.predict(stamp)
        missing = max(stamp - self._last_meas_stamp, 0.0)
        gate = self.p.reassoc_gate_m + self.p.reassoc_speed_mps * missing
        best = None
        for t in tracks:
            if t["id"] in self._known_ids or t["id"] == self._target_id:
                continue
            m = self._measure(t, stamp, intr)
            if m is None:
                continue
            d = float(np.hypot(*(m.xy - kf.position)))
            if d <= gate and (best is None or d < best[0]):
                best = (d, m)
        if best is None:
            return None
        self._target_id = best[1].track_id
        self._known_ids = {t["id"] for t in tracks} - {best[1].track_id}
        self._rejects = 0
        return best[1]

    def _accept(self, m, forced=False):
        """Feed the filter; False when the gate rejected the measurement.

        forced skips the chi-square gate (re-association already passed a distance gate).
        """
        if not self._kf.initialized:
            self._kf.init(m.stamp, m.xy, m.R)
            self._rejects = 0
            return True
        self._kf.predict(m.stamp)
        if forced or self._kf.mahalanobis2(m.xy, m.R) <= self.p.gate_chi2:
            self._kf.update(m.xy, m.R)
            self._rejects = 0
            return True
        self._rejects += 1
        if self._rejects >= self.p.reinit_after_rejects:
            self._kf.init(m.stamp, m.xy, m.R)
            self._rejects = 0
            return True
        return False

    def _pose_if_due(self, now, m):
        if self.state != TRACKING or now - m.stamp >= self.p.fresh_s:
            return None
        min_gap = 0.8 / self.p.max_rate_hz  # 20% slack so a camera running at the limit is not thinned by jitter
        if self._last_pub_stamp is not None and m.stamp - self._last_pub_stamp < min_gap:
            return None
        x, y = self._kf.position
        horizontal = math.hypot(x, y - self.p.color_offset_y)
        z = horizontal * math.tan(m.elevation)
        self._last_pub_stamp = m.stamp
        return PoseOutput(m.stamp, float(x), float(y), float(z), m.track_id)
