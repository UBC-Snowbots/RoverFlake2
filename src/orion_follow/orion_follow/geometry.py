"""Camera geometry for the follow tracker (pure numpy, no ROS).

Conventions (see contract.py):
  * optical frame: z forward, x right, y down. Pixels are rays here.
  * camera_link:   x forward, y left, z up. Everything the tracker publishes is here.
  The two differ by a fixed rotation, so no TF lookup is needed between them.

A person on the left of the image has a negative optical x and therefore a positive
camera_link y, so a positive bearing means "to the left".
"""

from dataclasses import dataclass
import math

import numpy as np

# Intel RealSense D415 colour sensor field of view, from the Intel RealSense D400 Series
# datasheet (document 337029-017), Table 3-18 "Color Sensor Properties - D415":
# horizontal 69.4 deg, vertical 42.5 deg, diagonal 77 deg. These are the sensor's full
# field of view; a different stream resolution or crop changes them, so a CameraInfo
# message (real calibration) always wins over these defaults when it is available.
D415_COLOR_HFOV_DEG = 69.4
D415_COLOR_VFOV_DEG = 42.5

# COCO keypoint order used by Orion.
L_SHOULDER, R_SHOULDER, L_HIP, R_HIP = 5, 6, 11, 12
TORSO_KEYPOINTS = (L_SHOULDER, R_SHOULDER, L_HIP, R_HIP)


@dataclass(frozen=True)
class Intrinsics:
    """Pinhole intrinsics in pixels for an image of width x height."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_fov(cls, width, height, hfov_deg=D415_COLOR_HFOV_DEG, vfov_deg=D415_COLOR_VFOV_DEG):
        fx = 0.5 * width / math.tan(math.radians(hfov_deg) / 2.0)
        fy = 0.5 * height / math.tan(math.radians(vfov_deg) / 2.0)
        return cls(fx, fy, width / 2.0, height / 2.0, int(width), int(height))

    @classmethod
    def from_camera_info(cls, k, width, height):
        """From a CameraInfo.k row-major 3x3. Returns None when K is not a real calibration."""
        if k is None or len(k) < 9 or not (k[0] > 0.0 and k[4] > 0.0):
            return None
        return cls(float(k[0]), float(k[4]), float(k[2]), float(k[5]), int(width), int(height))

    def scaled(self, width, height):
        """The same lens at another stream size (calibration at 1280x720 used at 640x480)."""
        if width == self.width and height == self.height:
            return self
        sx = width / self.width
        sy = height / self.height
        return Intrinsics(self.fx * sx, self.fy * sy, self.cx * sx, self.cy * sy, int(width), int(height))

    def pixel_to_optical_ray(self, u, v):
        """Unit ray through pixel (u, v) in the optical frame (x right, y down, z forward)."""
        ray = np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])
        return ray / np.linalg.norm(ray)

    def pixel_to_camera_ray(self, u, v):
        return optical_to_camera_link(self.pixel_to_optical_ray(u, v))

    def normalised_length(self, du, dv):
        """Length of a pixel displacement in normalised image units (metres per metre of depth)."""
        return math.hypot(du / self.fx, dv / self.fy)


def optical_to_camera_link(vec):
    """Fixed rotation optical (x right, y down, z fwd) -> camera_link (x fwd, y left, z up)."""
    return np.array([vec[2], -vec[0], -vec[1]])


def ray_angles(ray):
    """(bearing, elevation) of a camera_link vector. Bearing is positive to the left."""
    return math.atan2(ray[1], ray[0]), math.atan2(ray[2], math.hypot(ray[0], ray[1]))


def forward_to_horizontal_range(z, bearing):
    """Forward (optical z) distance -> horizontal radial range in the camera_link x-y plane."""
    return z / math.cos(bearing)


def horizontal_range_to_forward(r, bearing):
    return r * math.cos(bearing)


def position_from_range(range_m, bearing, elevation):
    """camera_link position of a point at horizontal range range_m along (bearing, elevation)."""
    return np.array([
        range_m * math.cos(bearing),
        range_m * math.sin(bearing),
        range_m * math.tan(elevation),
    ])


def visible_keypoints(keypoints, conf_min, width=None, height=None):
    """{index: (x, y)} of keypoints with confidence >= conf_min that lie inside the image."""
    out = {}
    for i, kp in enumerate(keypoints):
        x, y, c = kp[0], kp[1], kp[2]
        if c < conf_min:
            continue
        if width is not None and not (0.0 <= x < width):
            continue
        if height is not None and not (0.0 <= y < height):
            continue
        out[i] = (float(x), float(y))
    return out


def torso_point(box, keypoints, conf_min, width=None, height=None):
    """Pixel of the torso centre: median of the visible shoulder and hip keypoints.

    Falls back to the box centre when fewer than two torso keypoints are visible.
    Returns (u, v, source) with source "keypoints" or "box".
    """
    vis = visible_keypoints(keypoints, conf_min, width, height)
    pts = [vis[i] for i in TORSO_KEYPOINTS if i in vis]
    if len(pts) >= 2:
        return float(np.median([p[0] for p in pts])), float(np.median([p[1] for p in pts])), "keypoints"
    return 0.5 * (box[0] + box[2]), 0.5 * (box[1] + box[3]), "box"


def torso_span(keypoints, conf_min, intr):
    """Shoulder-to-hip span as (pixels, normalised image units), or (None, None).

    Uses each side whose shoulder and hip are both visible (same-side pairs have no
    left-right bias) and averages the spans of the sides that qualify. The normalised
    span divides pixel offsets by fx and fy so non-square pixels stay consistent.
    """
    vis = visible_keypoints(keypoints, conf_min, intr.width, intr.height)
    px, norm = [], []
    for s, h in ((L_SHOULDER, L_HIP), (R_SHOULDER, R_HIP)):
        if s in vis and h in vis:
            du, dv = vis[s][0] - vis[h][0], vis[s][1] - vis[h][1]
            px.append(math.hypot(du, dv))
            norm.append(intr.normalised_length(du, dv))
    if not px:
        return None, None
    return float(np.mean(px)), float(np.mean(norm))


def box_is_clipped(box, height, margin=3.0):
    """True when the box touches the top or bottom image border (body cut off)."""
    return box[1] <= margin or box[3] >= height - 1 - margin


def torso_polygon(box, keypoints, conf_min, shrink=0.7, width=None, height=None):
    """Pixel polygon (N x 2) of the torso interior, used to sample depth.

    The shoulder-hip quadrilateral shrunk toward its centre (the outline is where depth
    is wrong); a central rectangle of the box when any torso keypoint is missing.
    """
    vis = visible_keypoints(keypoints, conf_min, width, height)
    if all(i in vis for i in TORSO_KEYPOINTS):
        quad = np.array([vis[L_SHOULDER], vis[R_SHOULDER], vis[R_HIP], vis[L_HIP]])
        centre = quad.mean(axis=0)
        return centre + (quad - centre) * shrink
    bw = box[2] - box[0]
    bh = box[3] - box[1]
    x1, x2 = box[0] + 0.3 * bw, box[2] - 0.3 * bw
    y1, y2 = box[1] + 0.2 * bh, box[1] + 0.55 * bh
    return np.array([[x1, y1], [x2, y1], [x2, y2], [x1, y2]])


def polygon_mask(polygon, x0, y0, x1, y1):
    """Boolean mask (y1-y0, x1-x0) of pixel centres inside the polygon (even-odd rule)."""
    xs = np.arange(x0, x1) + 0.5
    ys = np.arange(y0, y1) + 0.5
    gx, gy = np.meshgrid(xs, ys)
    inside = np.zeros(gx.shape, dtype=bool)
    n = len(polygon)
    for i in range(n):
        ax, ay = polygon[i]
        bx, by = polygon[(i + 1) % n]
        if ay == by:
            continue
        crosses = (ay > gy) != (by > gy)
        x_at = ax + (gy - ay) * (bx - ax) / (by - ay)
        inside ^= crosses & (gx < x_at)
    return inside


@dataclass(frozen=True)
class PersonGeometry:
    """What the range sources need to know about one detection."""

    u: float
    v: float
    point_source: str  # "keypoints" or "box"
    ray: np.ndarray  # unit ray in camera_link
    bearing: float  # rad, positive left
    elevation: float  # rad, positive up
    torso_px: float | None  # shoulder-to-hip pixel span
    torso_norm: float | None  # same span in normalised image units
    height_px: float  # box height in pixels
    height_norm: float  # box height in normalised image units
    box_aspect: float  # box height / width
    clipped: bool  # body cut off at the top or bottom of the image
    half_width_angle: float  # half the box's angular width, rad


def analyse_person(box, keypoints, intr, conf_min):
    """Geometry of one detection: torso ray, bearing and the pixel sizes used for range."""
    w, h = intr.width, intr.height
    u, v, source = torso_point(box, keypoints, conf_min, w, h)
    ray = intr.pixel_to_camera_ray(u, v)
    bearing, elevation = ray_angles(ray)
    span_px, span_norm = torso_span(keypoints, conf_min, intr)
    bw = max(box[2] - box[0], 1e-6)
    bh = max(box[3] - box[1], 1e-6)
    half_angle = 0.5 * (
        math.atan2(box[2] - intr.cx, intr.fx) - math.atan2(box[0] - intr.cx, intr.fx)
    )
    return PersonGeometry(
        u=u,
        v=v,
        point_source=source,
        ray=ray,
        bearing=bearing,
        elevation=elevation,
        torso_px=span_px,
        torso_norm=span_norm,
        height_px=bh,
        height_norm=bh / intr.fy,
        box_aspect=bh / bw,
        clipped=box_is_clipped(box, h),
        half_width_angle=max(half_angle, 0.0),
    )


# ---------------------------------------------------------------- lidar helpers


def scan_to_points(ranges, angle_min, angle_increment, range_min, range_max):
    """LaserScan arrays -> (N, 3) points (z = 0) in the scan frame, dropping invalid returns."""
    r = np.asarray(ranges, dtype=float)
    ang = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= max(range_min, 1e-3)) & (r <= range_max)
    r, ang = r[ok], ang[ok]
    return np.stack([r * np.cos(ang), r * np.sin(ang), np.zeros_like(r)], axis=1)


def quaternion_to_matrix(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def transform_points(points, rotation, translation):
    """Apply p' = R p + t to an (N, 3) array."""
    return points @ np.asarray(rotation).T + np.asarray(translation)
