"""geometry.py: intrinsics, rays, bearing sign, torso point and monocular range (no ROS)."""

import math
import pathlib
import sys

import numpy as np
import pytest

PACKAGE_ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from follow_synthetic import HEIGHT, WIDTH, default_intrinsics, make_track  # noqa: E402
from orion_follow import geometry as geo  # noqa: E402
from orion_follow.range_fusion import RangeParams, monocular_range  # noqa: E402


@pytest.fixture()
def intr():
    return default_intrinsics()


def test_fov_intrinsics_match_hand_computation(intr):
    # fx = 320 / tan(34.7 deg) = 462.15 ; fy = 240 / tan(21.25 deg) = 617.2
    assert intr.fx == pytest.approx(462.15, abs=0.3)
    assert intr.fy == pytest.approx(617.2, abs=0.5)
    assert (intr.cx, intr.cy) == (320.0, 240.0)
    assert (intr.width, intr.height) == (WIDTH, HEIGHT)


def test_camera_info_used_when_k_is_real_and_scaled_to_the_stream():
    k = [900.0, 0.0, 640.0, 0.0, 905.0, 360.0, 0.0, 0.0, 1.0]
    full = geo.Intrinsics.from_camera_info(k, 1280, 720)
    half = full.scaled(640, 480)
    assert full.fx == 900.0 and full.cy == 360.0
    assert half.fx == pytest.approx(450.0)
    assert half.fy == pytest.approx(905.0 * 480 / 720)
    assert half.cx == pytest.approx(320.0)


def test_zero_k_is_not_a_calibration():
    assert geo.Intrinsics.from_camera_info([0.0] * 9, 640, 480) is None
    assert geo.Intrinsics.from_camera_info(None, 640, 480) is None


def test_principal_point_ray_is_straight_ahead(intr):
    ray = intr.pixel_to_camera_ray(320.0, 240.0)
    assert ray == pytest.approx([1.0, 0.0, 0.0])
    assert np.linalg.norm(ray) == pytest.approx(1.0)


def test_left_of_image_is_positive_y_and_positive_bearing(intr):
    ray = intr.pixel_to_camera_ray(100.0, 240.0)
    bearing, elevation = geo.ray_angles(ray)
    assert ray[1] > 0.0
    assert bearing > 0.0
    assert elevation == pytest.approx(0.0, abs=1e-12)
    # Mirror image: right of the image is negative.
    assert geo.ray_angles(intr.pixel_to_camera_ray(540.0, 240.0))[0] == pytest.approx(-bearing)


def test_image_edge_bearing_is_half_the_horizontal_fov(intr):
    bearing, _ = geo.ray_angles(intr.pixel_to_camera_ray(0.0, 240.0))
    assert math.degrees(bearing) == pytest.approx(34.7, abs=1e-6)


def test_up_in_image_is_positive_z(intr):
    ray = intr.pixel_to_camera_ray(320.0, 0.0)
    assert ray[2] > 0.0
    assert math.degrees(geo.ray_angles(ray)[1]) == pytest.approx(21.25, abs=1e-6)


def test_optical_to_camera_link_is_the_fixed_rotation():
    assert geo.optical_to_camera_link([1.0, 0.0, 0.0]) == pytest.approx([0.0, -1.0, 0.0])  # right -> -y
    assert geo.optical_to_camera_link([0.0, 1.0, 0.0]) == pytest.approx([0.0, 0.0, -1.0])  # down -> -z
    assert geo.optical_to_camera_link([0.0, 0.0, 1.0]) == pytest.approx([1.0, 0.0, 0.0])  # forward -> +x


def test_torso_point_is_median_of_visible_torso_keypoints(intr):
    kps = [[0, 0, 0.0] for _ in range(17)]
    kps[5] = [300, 100, 0.9]
    kps[6] = [340, 100, 0.9]
    kps[11] = [310, 200, 0.9]
    kps[12] = [900, 900, 0.9]  # outside the image: ignored
    kps[0] = [10, 10, 0.99]  # nose: not a torso keypoint
    u, v, src = geo.torso_point([0, 0, 640, 480], kps, 0.3, 640, 480)
    assert src == "keypoints"
    assert (u, v) == (310.0, 100.0)


def test_torso_point_falls_back_to_box_centre():
    kps = [[0, 0, 0.1] for _ in range(17)]
    u, v, src = geo.torso_point([100, 50, 300, 450], kps, 0.3, 640, 480)
    assert src == "box"
    assert (u, v) == (200.0, 250.0)


def test_torso_span_uses_same_side_pairs(intr):
    kps = [[0, 0, 0.0] for _ in range(17)]
    kps[5] = [300, 100, 0.9]
    kps[11] = [300, 200, 0.9]
    kps[6] = [340, 100, 0.9]  # right shoulder without a right hip: not paired with the left hip
    px, norm = geo.torso_span(kps, 0.3, intr)
    assert px == pytest.approx(100.0)
    assert norm == pytest.approx(100.0 / intr.fy)
    assert geo.torso_span([[0, 0, 0.0]] * 17, 0.3, intr) == (None, None)


def test_bearing_and_elevation_of_a_synthetic_person(intr):
    track = make_track(intr, 1, 4.0, 1.0, z=0.2)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    assert g.bearing == pytest.approx(math.atan2(1.0, 4.0), abs=1e-6)
    assert g.elevation == pytest.approx(math.atan2(0.2, math.hypot(4.0, 1.0)), abs=1e-6)
    assert g.point_source == "keypoints"
    assert not g.clipped


def test_person_on_the_left_has_positive_y_position(intr):
    left = make_track(intr, 1, 3.0, +1.0)
    right = make_track(intr, 2, 3.0, -1.0)
    gl = geo.analyse_person(left["box"], left["keypoints"], intr, 0.3)
    gr = geo.analyse_person(right["box"], right["keypoints"], intr, 0.3)
    pl = geo.position_from_range(3.0 / math.cos(gl.bearing), gl.bearing, gl.elevation)
    pr = geo.position_from_range(3.0 / math.cos(gr.bearing), gr.bearing, gr.elevation)
    assert pl[1] > 0.0 > pr[1]
    assert left["box"][0] < intr.cx  # and it really is on the left of the image


@pytest.mark.parametrize("z_forward", [2.0, 3.0, 5.0, 8.0])
def test_monocular_torso_range_matches_hand_computation(intr, z_forward):
    # A 0.5 m torso at z metres spans fy * 0.5 / z pixels (pinhole): 3 m -> 617.2 * 0.5 / 3 = 102.9 px.
    track = make_track(intr, 1, z_forward, 0.0)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    assert g.torso_px == pytest.approx(intr.fy * 0.5 / z_forward, rel=1e-9)
    est = monocular_range(g, RangeParams())
    assert est.source == "monocular" and est.basis == "torso"
    assert est.range_m == pytest.approx(z_forward, rel=1e-6)
    # One-sigma: 8 % prior and 2*sqrt(2)/span from keypoints
    rel = math.hypot(0.08, math.sqrt(2.0) * 2.0 / g.torso_px)
    assert est.sigma_m == pytest.approx(z_forward * rel, rel=1e-6)


def test_monocular_range_is_horizontal_range_off_axis(intr):
    track = make_track(intr, 1, 4.0, 2.0)  # forward 4 m, left 2 m -> horizontal range sqrt(20)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    est = monocular_range(g, RangeParams())
    assert est.range_m == pytest.approx(math.hypot(4.0, 2.0), rel=1e-3)


def test_monocular_torso_length_override_and_calibrated_sigma(intr):
    track = make_track(intr, 1, 4.0, 0.0, torso_length=0.6)
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    prior = monocular_range(g, RangeParams())  # assumes 0.5 m: 4 * 0.5 / 0.6 would be wrong by 17 %
    assert prior.range_m == pytest.approx(4.0 * 0.5 / 0.6, rel=1e-6)
    cal = monocular_range(g, RangeParams(), torso_length_m=0.6, calibrated=True)
    assert cal.range_m == pytest.approx(4.0, rel=1e-6)
    assert cal.sigma_m < prior.sigma_m


def test_monocular_falls_back_to_body_height(intr):
    track = make_track(intr, 1, 5.0, 0.0, z=-0.2)
    track["keypoints"] = [[0.0, 0.0, 0.0] for _ in range(17)]  # no keypoints at all
    # Make the box a true 1.75 m person at 5 m.
    top = intr.cy - intr.fy * (1.75 - 0.9 - 0.2) / 5.0
    bottom = intr.cy + intr.fy * (0.9 + 0.2) / 5.0
    track["box"] = [290.0, top, 350.0, bottom]
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    est = monocular_range(g, RangeParams())
    assert est.basis == "height"
    assert est.range_m == pytest.approx(5.0, rel=1e-6)


def test_monocular_rejects_a_body_cut_off_at_the_image_edge(intr):
    track = make_track(intr, 1, 2.0, 0.0, z=-0.2)
    track["keypoints"] = [[0.0, 0.0, 0.0] for _ in range(17)]
    track["box"] = [250.0, 0.0, 400.0, 479.0]
    g = geo.analyse_person(track["box"], track["keypoints"], intr, 0.3)
    assert g.clipped
    assert monocular_range(g, RangeParams()) is None


def test_torso_polygon_is_inside_the_shoulder_hip_quad(intr):
    track = make_track(intr, 1, 3.0, 0.0)
    poly = geo.torso_polygon(track["box"], track["keypoints"], 0.3, shrink=0.5, width=640, height=480)
    kp = np.array(track["keypoints"])
    assert poly[:, 0].min() > kp[[5, 6, 11, 12], 0].min()
    assert poly[:, 0].max() < kp[[5, 6, 11, 12], 0].max()
    mask = geo.polygon_mask(poly, 0, 0, 640, 480)
    area = 0.5 * abs(
        np.dot(poly[:, 0], np.roll(poly[:, 1], -1)) - np.dot(poly[:, 1], np.roll(poly[:, 0], -1))
    )
    assert mask.sum() == pytest.approx(area, rel=0.05)


def test_scan_points_and_transform():
    pts = geo.scan_to_points([1.0, np.inf, 2.0, 0.0, 30.0], 0.0, math.pi / 2, 0.15, 25.0)
    assert pts.shape == (2, 3)  # inf, 0.0 and out-of-range returns dropped
    assert pts[0] == pytest.approx([1.0, 0.0, 0.0])
    assert pts[1] == pytest.approx([-2.0, 0.0, 0.0], abs=1e-9)  # index 2 -> 180 deg
    # A laser 0.053 m ahead of and 0.058 m below the camera: points shift by (+0.053, 0, -0.058)
    # camera_link <- laser is a translation here.
    out = geo.transform_points(pts, np.eye(3), (0.053, 0.0, -0.058))
    assert out[0] == pytest.approx([1.053, 0.0, -0.058])
    # 90 deg yaw: laser x axis points to camera_link +y
    yaw = geo.quaternion_to_matrix(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert geo.transform_points(pts[:1], yaw, (0, 0, 0))[0] == pytest.approx([0.0, 1.0, 0.0])
