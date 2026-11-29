"""range_fusion.py: monocular calibration, lidar gating, depth, and fusion (no ROS)."""

import math
import pathlib
import sys

import numpy as np
import pytest

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from follow_synthetic import default_intrinsics, make_track, torso_polygon_depth_frame  # noqa: E402
from orion_follow import geometry as geo  # noqa: E402
from orion_follow.range_fusion import (  # noqa: E402
    DepthFrame,
    RangeMeasurement,
    RangeParams,
    TorsoCalibrator,
    depth_range,
    fuse,
    lidar_range,
    monocular_range,
)

P = RangeParams()


def lid(r, s=0.05):
    return RangeMeasurement("lidar", r, s)


def dep(r, s=0.05):
    return RangeMeasurement("depth", r, s)


def mono(r, s=0.3):
    return RangeMeasurement("monocular", r, s)


# ------------------------------------------------------------------- fusion


def test_agreeing_sources_are_fused_by_inverse_variance():
    out = fuse([lid(3.00, 0.05), dep(3.04, 0.05), mono(3.3, 0.3)], P)
    assert out.source == "fused"
    assert not out.disagree
    assert set(out.used) == {"lidar", "depth", "monocular"}
    # Two 0.05 sigma sources dominate: the result is close to 3.02 and tighter than either.
    assert out.range_m == pytest.approx(3.02, abs=0.03)
    assert out.sigma_m < 0.05
    expected = 1.0 / math.sqrt(1 / 0.05 ** 2 + 1 / 0.05 ** 2 + 1 / 0.3 ** 2)
    assert out.sigma_m == pytest.approx(expected, rel=1e-9)


def test_two_agreeing_sources_report_fused_and_one_source_reports_its_name():
    assert fuse([lid(3.0), mono(3.1)], P).source == "fused"
    single = fuse([None, None, mono(3.1)], P)
    assert single.source == "monocular" and single.range_m == 3.1 and single.sigma_m == 0.3
    assert fuse([lid(2.5), None, None], P).source == "lidar"


def test_disagreement_takes_the_nearer_and_marks_it():
    out = fuse([lid(2.0, 0.05), dep(3.0, 0.05)], P)
    assert out.disagree
    assert out.source == "lidar" and out.range_m == pytest.approx(2.0)
    # The reported sigma covers the gap, so the filter does not trust a disputed range.
    assert out.sigma_m == pytest.approx(1.0 / P.agree_sigmas)
    # Same inputs, other way round: still the nearer one.
    swapped = fuse([lid(3.0, 0.05), dep(2.0, 0.05)], P)
    assert swapped.source == "depth" and swapped.range_m == pytest.approx(2.0)


def test_a_nearer_noisy_source_beats_a_farther_agreeing_pair():
    out = fuse([lid(4.0, 0.05), dep(4.02, 0.05), mono(2.5, 0.1)], P)
    assert out.disagree
    assert out.source == "monocular" and out.range_m == pytest.approx(2.5)


def test_the_agreeing_pair_wins_when_it_is_the_nearer_group():
    out = fuse([lid(3.0, 0.05), dep(3.02, 0.05), mono(4.5, 0.2)], P)
    assert out.disagree
    assert out.source == "fused" and set(out.used) == {"lidar", "depth"}
    assert out.range_m == pytest.approx(3.01, abs=0.01)


def test_missing_and_unhealthy_sources_are_dropped():
    assert fuse([None, None, None], P) is None
    assert fuse([], P) is None
    bad_sigma = RangeMeasurement("depth", 3.0, 5.0)  # worse than max_sigma_m
    out_of_range = RangeMeasurement("lidar", 40.0, 0.05)
    assert fuse([bad_sigma, out_of_range], P) is None
    out = fuse([bad_sigma, out_of_range, mono(3.2)], P)
    assert out.source == "monocular" and out.range_m == 3.2


# ----------------------------------------------------------------- monocular


def test_calibrator_learns_the_real_torso_length_from_a_lidar_reference():
    intr = default_intrinsics()
    cal = TorsoCalibrator(P)
    assert cal.length_m == P.torso_length_m and not cal.calibrated
    for i in range(P.calib_samples):
        track = make_track(intr, 1, 3.0 + 0.1 * i, 0.0, torso_length=0.58)
        g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
        cal.add(lid(3.0 + 0.1 * i), g)
    assert cal.calibrated
    assert cal.length_m == pytest.approx(0.58, rel=1e-6)
    # After calibration monocular is exact for this person.
    track = make_track(intr, 1, 6.0, 0.5, torso_length=0.58)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    est = monocular_range(g, P, cal.length_m, cal.calibrated)
    assert est.range_m == pytest.approx(math.hypot(6.0, 0.5), rel=1e-3)


def test_calibrator_ignores_monocular_noisy_and_absurd_references():
    intr = default_intrinsics()
    cal = TorsoCalibrator(P)
    track = make_track(intr, 1, 3.0, 0.0)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    for _ in range(20):
        cal.add(mono(3.0, 0.05), g)  # a monocular reference would only learn its own prior
        cal.add(lid(3.0, 0.5), g)  # too noisy
        cal.add(lid(1.0, 0.05), g)  # implies a 0.17 m torso: absurd
    assert not cal.calibrated
    cal.reset()
    assert cal.length_m == P.torso_length_m


# --------------------------------------------------------------------- lidar


def shin_points(cx, cy, n=4, spread=0.2):
    """A few returns on a person at (cx, cy) in camera_link, front surface first."""
    ys = np.linspace(cy - spread / 2, cy + spread / 2, n)
    return np.stack([np.full(n, cx), ys], axis=1)


def geometry_at(x, y):
    intr = default_intrinsics()
    t = make_track(intr, 1, x, y)
    return geo.analyse_person(t["box"], t["keypoints"], intr, 0.3)


def test_lidar_takes_the_cluster_in_the_bearing_gate_and_adds_the_surface_offset():
    g = geometry_at(3.0, 0.5)
    pts = shin_points(2.94, 0.5)
    out = lidar_range(pts, g, P, prior_range=3.0)
    assert out.source == "lidar" and out.sigma_m == P.lidar_sigma_m
    expected_surface = float(np.median(np.hypot(pts[:, 0], pts[:, 1])))
    assert out.range_m == pytest.approx(expected_surface + P.lidar_surface_offset_m)


def test_lidar_gate_excludes_a_bystander_beside_the_person():
    g = geometry_at(4.0, 0.0)
    person = shin_points(3.95, 0.0)
    bystander = shin_points(3.95, 1.2)  # 1.2 m to the left, same range
    out = lidar_range(np.vstack([person, bystander]), g, P, prior_range=4.0)
    assert out.range_m == pytest.approx(3.95 + P.lidar_surface_offset_m, abs=0.01)
    assert lidar_range(bystander, g, P, prior_range=4.0) is None


def test_lidar_prefers_the_nearest_consistent_cluster():
    g = geometry_at(4.0, 0.0)
    # A wall behind and beside the person; the person hides the part directly behind them.
    wall_behind = np.stack([np.full(6, 6.0), np.linspace(0.25, 0.6, 6)], axis=1)
    person = shin_points(3.9, 0.0)
    out = lidar_range(np.vstack([wall_behind, person]), g, P, prior_range=None)
    assert out.range_m == pytest.approx(3.9 + P.lidar_surface_offset_m, abs=0.01)


def test_lidar_range_prior_window_rejects_a_far_cluster():
    g = geometry_at(3.0, 0.0)
    far = shin_points(6.0, 0.0)
    assert lidar_range(far, g, P, prior_range=3.0) is None
    assert lidar_range(far, g, P, prior_range=None) is not None


def test_lidar_rejects_a_cluster_wider_than_a_person():
    g = geometry_at(3.0, 0.0)
    ys = np.linspace(-1.0, 1.0, 19)  # 2 m wall, returns 0.11 m apart; only its middle is in the gate
    wall = np.stack([np.full(19, 3.0), ys], axis=1)
    assert lidar_range(wall, g, P, prior_range=3.0) is None


def test_lidar_single_return_only_counts_beyond_the_far_range_and_is_flagged():
    near = geometry_at(3.0, 0.0)
    assert lidar_range(np.array([[2.95, 0.0]]), near, P, prior_range=3.0) is None
    far = geometry_at(9.0, 0.0)
    out = lidar_range(np.array([[8.95, 0.0]]), far, P, prior_range=9.0)
    assert out is not None and out.sigma_m == P.lidar_far_sigma_m


def test_lidar_with_no_points_is_none():
    g = geometry_at(3.0, 0.0)
    assert lidar_range(np.empty((0, 2)), g, P) is None
    assert lidar_range(None, g, P) is None


def test_lidar_ray_origin_is_the_colour_imager():
    # Person straight ahead of the colour imager, which is 0.015 m left of camera_link.
    g = geometry_at(3.0, 0.015)
    pts = np.array([[2.94, 0.0], [2.94, 0.03]])
    out = lidar_range(pts, g, P, prior_range=3.0, origin_xy=(0.0, 0.015))
    assert out.range_m == pytest.approx(2.94 + P.lidar_surface_offset_m, abs=1e-3)


# --------------------------------------------------------------------- depth


def make_depth(intr, track, z, **kw):
    return DepthFrame(0.0, torso_polygon_depth_frame(intr, track, z, **kw), 0.001)


def test_depth_median_over_the_torso_and_sigma_formula():
    intr = default_intrinsics()
    track = make_track(intr, 1, 5.0, 0.0)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    out = depth_range(make_depth(intr, track, 5.0), g, track["box"], track["keypoints"], intr, P)
    assert out.source == "depth"
    assert out.range_m == pytest.approx(5.0, abs=1e-3)
    # sigma = z^2 * 0.08 / (fx * 0.055) = 25 * 0.08 / (462.15 * 0.055) = 0.0787
    assert out.sigma_m == pytest.approx(25 * 0.08 / (intr.fx * 0.055), rel=1e-6)
    assert out.sigma_m == pytest.approx(0.0787, abs=2e-4)


def test_depth_floor_on_sigma_at_short_range():
    intr = default_intrinsics()
    track = make_track(intr, 1, 2.0, 0.0)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    out = depth_range(make_depth(intr, track, 2.0), g, track["box"], track["keypoints"], intr, P)
    assert out.sigma_m == P.depth_sigma_min_m  # formula gives 0.0126, below the floor


def test_depth_float32_metres_and_horizontal_range_off_axis():
    intr = default_intrinsics()
    track = make_track(intr, 1, 4.0, 1.5)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    frame = DepthFrame(
        0.0, torso_polygon_depth_frame(intr, track, 4.0, scale=1.0, dtype=np.float32), 1.0
    )
    out = depth_range(frame, g, track["box"], track["keypoints"], intr, P)
    assert out.range_m == pytest.approx(math.hypot(4.0, 1.5), rel=1e-3)  # forward depth -> horizontal range


def test_depth_needs_30_percent_valid_pixels():
    intr = default_intrinsics()
    track = make_track(intr, 1, 3.0, 0.0)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    sparse = make_depth(intr, track, 3.0, fill=0.2)
    assert depth_range(sparse, g, track["box"], track["keypoints"], intr, P) is None
    enough = make_depth(intr, track, 3.0, fill=0.6)
    assert depth_range(enough, g, track["box"], track["keypoints"], intr, P).range_m == pytest.approx(3.0, abs=1e-3)
    holes = DepthFrame(0.0, np.zeros((480, 640), dtype=np.uint16), 0.001)
    assert depth_range(holes, g, track["box"], track["keypoints"], intr, P) is None


def test_depth_rejects_outlier_pixels_far_from_the_median():
    intr = default_intrinsics()
    track = make_track(intr, 1, 3.0, 0.0)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    data = torso_polygon_depth_frame(intr, track, 3.0)
    # A quarter of the torso is background at 7 m: median stays on the person.
    x1, y1, x2, y2 = (int(v) for v in track["box"])
    data[y1:y2, x1 : x1 + (x2 - x1) // 4] = 7000
    out = depth_range(DepthFrame(0.0, data, 0.001), g, track["box"], track["keypoints"], intr, P)
    assert out.range_m == pytest.approx(3.0, abs=0.01)
