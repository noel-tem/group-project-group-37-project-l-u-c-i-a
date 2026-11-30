"""Distance from the two eyes' pictures, on made-up pictures with a known shift, and the calibration file."""

import math

import pytest

np = pytest.importorskip('numpy')
cv2 = pytest.importorskip('cv2')
import stereo   # noqa: E402

WIDTH, HEIGHT = 1280, 720


def texture(seed=0):
    """A grey picture with detail everywhere, like a patterned shirt."""
    noise = np.random.default_rng(seed).integers(0, 256, (HEIGHT, WIDTH)).astype(np.uint8)
    return cv2.GaussianBlur(noise, (5, 5), 1.2)


def shifted(picture, disparity):
    """The right eye's view of a flat scene: everything disparity pixels further left."""
    move = np.float32([[1, 0, -disparity], [0, 1, 0]])
    return cv2.warpAffine(picture, move, (WIDTH, HEIGHT), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)


def expected(geometry, disparity):
    return geometry.fx * geometry.baseline_m / disparity


@pytest.mark.parametrize('disparity', [32.0, 31.5, 12.25, 80.0])
def test_distance_from_known_shift(disparity):
    geometry = stereo.nominal_geometry(WIDTH, HEIGHT)
    left = texture()
    found = stereo.measure(geometry, left, shifted(left, disparity), 640, 360, 13)
    assert found is not None
    distance, u, v = found
    assert distance == pytest.approx(expected(geometry, disparity), rel=0.02)
    assert (u, v) == (640, 360)


def test_plain_spot_gives_nothing():
    geometry = stereo.nominal_geometry(WIDTH, HEIGHT)
    plain = np.full((HEIGHT, WIDTH), 128, np.uint8)
    assert stereo.measure(geometry, plain, plain, 640, 360, 13) is None


def test_no_match_gives_nothing():
    geometry = stereo.nominal_geometry(WIDTH, HEIGHT)
    assert stereo.measure(geometry, texture(1), texture(2), 640, 360, 13) is None


def test_too_close_gives_nothing():
    geometry = stereo.nominal_geometry(WIDTH, HEIGHT)
    left = texture()
    too_big = geometry.fx * geometry.baseline_m / 0.25           # nearer than the 0.4 m it looks for
    assert stereo.measure(geometry, left, shifted(left, too_big), 640, 360, 13) is None


def test_edge_of_picture_gives_nothing():
    geometry = stereo.nominal_geometry(WIDTH, HEIGHT)
    left = texture()
    right = shifted(left, 30)
    assert stereo.measure(geometry, left, right, 5, 360, 13) is None          # no room for the square
    assert stereo.measure(geometry, left, right, 640, 2, 13) is None
    assert stereo.measure(geometry, left, right, 640, float('nan'), 13) is None


def test_rows_slightly_off_still_match():
    geometry = stereo.nominal_geometry(WIDTH, HEIGHT)
    left = texture()
    move = np.float32([[1, 0, -40], [0, 1, 2]])                  # right eye 2 rows lower, uncalibrated
    right = cv2.warpAffine(left, move, (WIDTH, HEIGHT), borderMode=cv2.BORDER_REFLECT)
    distance, _, _ = stereo.measure(geometry, left, right, 640, 360, 13)
    assert distance == pytest.approx(expected(geometry, 40), rel=0.02)


def test_position_axes_like_the_zed_sdk():
    geometry = stereo.nominal_geometry(WIDTH, HEIGHT)
    x, y, z = stereo.position(geometry, geometry.cx, geometry.cy, 2.0)
    assert (x, y, z) == (2.0, 0.0, 0.0)
    x, y, z = stereo.position(geometry, geometry.cx + geometry.fx, geometry.cy - geometry.fy / 2, 2.0)
    assert x == 2.0
    assert y == pytest.approx(-2.0)      # to the right in the picture = negative y (y is to the left)
    assert z == pytest.approx(1.0)       # higher in the picture = up


CONF = """[LEFT_CAM_2K]
fx=1056.0
fy=1056.0
cx=1103.5
cy=620.5
k1=0
k2=0
p1=0
p2=0
k3=0

[LEFT_CAM_HD]
fx={fx}
fy={fx}
cx=639.5
cy=359.5
k1={k1}
k2=0
p1=0
p2=0
k3=0

[RIGHT_CAM_HD]
fx={fx}
fy={fx}
cx=639.5
cy=359.5
k1={k1}
k2=0
p1=0
p2=0
k3=0

[STEREO]
Baseline=120.0
{ty}=0.0
TZ=0.0
{cv}={rot}
RX_HD=0.0
RZ_HD=0.0

[MISC]
Sensor_ID=1
"""


def write_conf(tmp_path, fx=528.0, k1=0.0, rot=0.0, ty='TY', cv='CV_HD', name='SN12345678.conf'):
    path = tmp_path / name
    path.write_text(CONF.format(fx=fx, k1=k1, rot=rot, ty=ty, cv=cv))
    return str(path)


def test_calibration_file_read(tmp_path):
    geometry = stereo.read_calibration(write_conf(tmp_path), WIDTH, HEIGHT)
    assert geometry.rectify is not None
    assert geometry.fx == pytest.approx(528.0, rel=0.01)
    assert geometry.baseline_m == pytest.approx(0.120, rel=0.001)
    assert geometry.source == 'SN12345678.conf'
    u, v = stereo.straighten_point(geometry, 640.0, 360.0)
    assert u == pytest.approx(640.0, abs=1.0) and v == pytest.approx(360.0, abs=1.0)


def test_distance_with_calibration(tmp_path):
    geometry = stereo.read_calibration(write_conf(tmp_path), WIDTH, HEIGHT)
    left = texture()
    distance, _, _ = stereo.measure(geometry, left, shifted(left, 30.0), 640, 360, 13)
    assert distance == pytest.approx(528.0 * 0.12 / 30.0, rel=0.03)


def test_calibration_with_distortion_and_rotation_reads(tmp_path):
    geometry = stereo.read_calibration(write_conf(tmp_path, k1=-0.05, rot=0.002), WIDTH, HEIGHT)
    assert math.isfinite(geometry.fx) and geometry.fx > 300
    u, v = stereo.straighten_point(geometry, 300.0, 200.0)
    assert math.isfinite(u) and math.isfinite(v)


def test_other_key_spellings(tmp_path):
    geometry = stereo.read_calibration(write_conf(tmp_path, ty='TY_HD', cv='RY_HD', rot=0.001), WIDTH, HEIGHT)
    assert geometry.baseline_m == pytest.approx(0.120, rel=0.01)


def test_vga_needs_its_own_section(tmp_path):
    with pytest.raises(ValueError, match='LEFT_CAM_VGA'):
        stereo.read_calibration(write_conf(tmp_path), 672, 376)


def test_error_page_is_not_a_calibration(tmp_path):
    page = tmp_path / 'SN25161264.conf'
    page.write_text('ERROR : Serial number not found !')
    with pytest.raises(ValueError):
        stereo.read_calibration(str(page), WIDTH, HEIGHT)


def test_unknown_picture_size(tmp_path):
    with pytest.raises(ValueError):
        stereo.read_calibration(write_conf(tmp_path), 1000, 500)


def test_find_calibration(tmp_path):
    assert stereo.find_calibration(str(tmp_path)) is None
    assert stereo.find_calibration('none') is None
    assert stereo.find_calibration('') is None
    path = write_conf(tmp_path)
    assert stereo.find_calibration(str(tmp_path)) == path
    assert stereo.find_calibration(path) == path
    assert stereo.find_calibration(str(tmp_path / 'missing.conf')) is None
