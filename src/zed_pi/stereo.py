"""
How far away a spot in the ZED's left picture is, from where the same spot
shows up in the right picture: the two lenses are 12 cm apart, so the nearer
something is, the more it shifts between the two (the disparity, in pixels).
distance = focal length (pixels) x lens spacing / disparity.

With the camera's factory calibration file (SN<serial>.conf, what the ZED SDK
downloads from Stereolabs) both pictures are straightened first: lens
distortion removed and rows lined up, only around the spots measured, so it's
cheap. Without the file, rough ZED 2 values are used: the distances are less
accurate, more so away from the middle of the picture.

The calibration file (INI style, Stereolabs' docs "Camera Calibration"):
[LEFT_CAM_HD] / [RIGHT_CAM_HD] (and _2K, _FHD, _VGA): fx, fy, cx, cy and
distortion k1, k2, p1, p2, k3 for that picture size; [STEREO]: Baseline (mm),
TY, TZ (mm), and the small rotation between the lenses as RX_HD, CV_HD (also
called RY), RZ_HD (Rodrigues). Read the way Stereolabs' own OpenCV sample does:
T = [-Baseline, TY, TZ], R = Rodrigues([RX, CV, RZ]).
"""

import configparser
import glob
import math
import os

import cv2
import numpy as np

ZED2_BASELINE_M = 0.12          # spacing of the ZED 2's two lenses
NOMINAL_FX_PER_WIDTH = 0.4125   # ZED 2 focal length per picture width (about 528 px at 1280): only without a calibration file

# The calibration file's name for each picture size, by one eye's width.
RESOLUTION_KEYS = {2208: '2K', 1920: 'FHD', 1280: 'HD', 672: 'VGA'}


class Geometry:
    """What turns pixels into meters for one picture size (one eye: width x height)."""

    def __init__(self, width, height, fx, fy, cx, cy, baseline_m, source, rectify=None):
        self.width = int(width)
        self.height = int(height)
        self.fx = float(fx)
        self.fy = float(fy)
        self.cx = float(cx)
        self.cy = float(cy)
        self.baseline_m = float(baseline_m)
        self.source = source            # for the log: the calibration file, or 'nominal'
        self.rectify = rectify          # None, or the straightening maps (read_calibration)

    def describe(self):
        return (f'{self.source}: focal {self.fx:.1f} px, lenses {self.baseline_m * 100:.2f} cm apart, '
                f'{"straightened" if self.rectify else "not straightened"}')


def nominal_geometry(width, height):
    """Rough ZED 2 values, for when there's no calibration file."""
    fx = NOMINAL_FX_PER_WIDTH * width
    return Geometry(width, height, fx, fx, (width - 1) / 2.0, (height - 1) / 2.0,
                    ZED2_BASELINE_M, 'nominal ZED 2 values (no calibration file)')


def find_calibration(path):
    """The calibration file to use: path itself, or the first SN*.conf in that folder; None if there's none."""
    if not path or path.lower() == 'none':
        return None
    if os.path.isdir(path):
        files = sorted(glob.glob(os.path.join(path, 'SN*.conf'))) or sorted(glob.glob(os.path.join(path, '*.conf')))
        return files[0] if files else None
    return path if os.path.isfile(path) else None


def _value(section, *names, default=0.0):
    """The first of names that the section has (names aren't case-sensitive), as a float."""
    for name in names:
        if name in section:
            return float(section[name])
    return default


def read_calibration(path, width, height):
    """
    Geometry from the ZED's calibration file, for pictures width x height (one
    eye). Raises ValueError if the file doesn't fit, e.g. when the download
    gave an error page instead of a calibration.
    """
    key = RESOLUTION_KEYS.get(int(width))
    if key is None:
        raise ValueError(f'no calibration for pictures {width} px wide')
    config = configparser.ConfigParser(strict=False)
    try:
        with open(path, encoding='utf-8-sig') as f:
            config.read_file(f)
    except (OSError, UnicodeDecodeError, configparser.Error) as exc:
        raise ValueError(f"{os.path.basename(path)} isn't a calibration file ({type(exc).__name__})") from None
    names = (f'LEFT_CAM_{key}', f'RIGHT_CAM_{key}', 'STEREO')
    for name in names:
        if not config.has_section(name):
            raise ValueError(f'{os.path.basename(path)} has no [{name}] section')
    left, right, stereo = (config[name] for name in names)

    def camera(section):
        K = np.array([[_value(section, 'fx'), 0.0, _value(section, 'cx')],
                      [0.0, _value(section, 'fy'), _value(section, 'cy')],
                      [0.0, 0.0, 1.0]])
        D = np.array([_value(section, name) for name in ('k1', 'k2', 'p1', 'p2', 'k3')])   # OpenCV's order
        if K[0, 0] <= 0 or K[1, 1] <= 0:
            raise ValueError(f'{os.path.basename(path)}: no focal length for {key}')
        return K, D

    try:
        K1, D1 = camera(left)
        K2, D2 = camera(right)
        baseline_mm = _value(stereo, 'Baseline')
        T = np.array([[-baseline_mm],
                      [_value(stereo, 'TY', f'TY_{key}')],
                      [_value(stereo, 'TZ', f'TZ_{key}')]])
        rotation = np.array([_value(stereo, f'RX_{key}', 'RX'),
                             _value(stereo, f'CV_{key}', f'RY_{key}', 'CV', 'RY'),
                             _value(stereo, f'RZ_{key}', 'RZ')])
    except ValueError:
        raise ValueError(f'{os.path.basename(path)} has a value that isn\'t a number') from None
    if not 10.0 < baseline_mm < 1000.0:
        raise ValueError(f'{os.path.basename(path)}: odd lens spacing ({baseline_mm} mm)')
    R, _ = cv2.Rodrigues(rotation)
    size = (int(width), int(height))
    R1, R2, P1, P2 = cv2.stereoRectify(K1, D1, K2, D2, size, R, T,
                                       flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)[:4]
    left_map = cv2.initUndistortRectifyMap(K1, D1, R1, P1, size, cv2.CV_32FC1)
    right_map = cv2.initUndistortRectifyMap(K2, D2, R2, P2, size, cv2.CV_32FC1)
    rectify = {'K1': K1, 'D1': D1, 'R1': R1, 'P1': P1, 'left_map': left_map, 'right_map': right_map}
    baseline_m = abs(float(P2[0, 3]) / float(P2[0, 0])) / 1000.0
    return Geometry(width, height, P1[0, 0], P1[1, 1], P1[0, 2], P1[1, 2], baseline_m,
                    os.path.basename(path), rectify)


def straighten_point(geometry, u, v):
    """A pixel of the left picture as it lands in the straightened left picture."""
    r = geometry.rectify
    if r is None:
        return float(u), float(v)
    out = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), r['K1'], r['D1'], R=r['R1'], P=r['P1'])
    return float(out[0, 0, 0]), float(out[0, 0, 1])


def _cut(geometry, gray, side, r0, r1, c0, c1):
    """Rows r0..r1-1, columns c0..c1-1 of a (straightened, with a calibration) grey picture."""
    if geometry.rectify is None:
        return gray[r0:r1, c0:c1]
    map_x, map_y = geometry.rectify[side]
    return cv2.remap(gray, np.ascontiguousarray(map_x[r0:r1, c0:c1]),
                     np.ascontiguousarray(map_y[r0:r1, c0:c1]), cv2.INTER_LINEAR)


def measure(geometry, left_gray, right_gray, u, v, patch_half,
            min_m=0.4, max_m=12.0, min_score=0.6, min_texture=4.0):
    """
    Distance in meters to the left picture's pixel (u, v), by finding a small
    square around it in the right picture (same rows, shifted left). Returns
    (distance, u, v) with u, v in the straightened picture (for position()),
    or None when it can't be told: too plain a spot (a blank wall or shirt),
    no clear match, nearer than min_m or farther than max_m, or too close to
    the picture's edge.
    """
    u, v = straighten_point(geometry, u, v)
    if not (math.isfinite(u) and math.isfinite(v)):
        return None
    ui, vi = int(round(u)), int(round(v))
    h = int(patch_half)
    slack = 3 if geometry.rectify is not None else max(3, int(round(4 * geometry.height / 720.0)))   # rows up/down
    r0, r1 = vi - h, vi + h + 1
    c0, c1 = ui - h, ui + h + 1
    if r0 - slack < 0 or r1 + slack > geometry.height or c0 < 0 or c1 > geometry.width:
        return None
    reach = min(int(math.ceil(geometry.fx * geometry.baseline_m / min_m)), c0)     # biggest shift looked at
    if reach < 2:
        return None
    patch = _cut(geometry, left_gray, 'left_map', r0, r1, c0, c1)
    if float(patch.std()) < min_texture:
        return None
    strip = _cut(geometry, right_gray, 'right_map', r0 - slack, r1 + slack, c0 - reach, c1)
    scores = cv2.matchTemplate(strip, patch, cv2.TM_CCOEFF_NORMED)    # rows: up/down slack; columns: shift reach..0
    _, best, _, (bx, by) = cv2.minMaxLoc(scores)
    if not math.isfinite(best) or best < min_score or bx == 0:          # bx == 0: at the near limit, not a real match
        return None
    offset = float(bx)
    if bx < scores.shape[1] - 1:                                        # between pixels: top of a parabola through 3 scores
        a, b, c = (float(s) for s in scores[by, bx - 1:bx + 2])
        bend = a - 2.0 * b + c
        if bend < 0:
            offset += 0.5 * (a - c) / bend
    disparity = reach - offset
    if disparity <= 0.0:
        return None
    distance = geometry.fx * geometry.baseline_m / disparity
    if not min_m <= distance <= max_m:
        return None
    return distance, u, v


def position(geometry, u, v, distance):
    """
    Meters from the camera, the way follow_sender.py sends them (the ZED SDK's
    RIGHT_HANDED_Z_UP_X_FWD): x forward, y to the left, z up.
    """
    right = (u - geometry.cx) * distance / geometry.fx
    down = (v - geometry.cy) * distance / geometry.fy
    return (distance, -right, -down)
