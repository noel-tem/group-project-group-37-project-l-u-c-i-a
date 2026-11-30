"""Tests for logic.py. Run from src/ros2/lucia_web:  python3 -m pytest test"""

import base64
import math

import pytest

from lucia_web.logic import (AutoResume, RateMeter, Trail, camera_url, clamp_speed, cpu_percent,
                             cpu_times, drive_to_twist, encode_grid,
                             log_level_name, mapped_area_m2, mission_text,
                             parse_loadavg, parse_meminfo, parse_temp,
                             radar_nearest, scan_to_radar, thin_path,
                             topic_status, valid_map_name, yaw_from_quaternion)


def test_drive_scales_to_max_speeds():
    assert drive_to_twist(1, -1, 0.15, 0.6) == (0.15, -0.6)
    assert drive_to_twist(0.5, 0, 0.2, 1.0) == (0.1, 0.0)


def test_drive_clamps_out_of_range():
    assert drive_to_twist(5, -9, 0.15, 0.6) == (0.15, -0.6)


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), 'fast', None])
def test_drive_bad_input_means_stop(bad):
    assert drive_to_twist(bad, 0, 0.15, 0.6) == (0.0, 0.0)
    assert drive_to_twist(0, bad, 0.15, 0.6) == (0.0, 0.0)


@pytest.mark.parametrize('name', ['room3', 'Room_2', 'lab-a', 'a' * 40])
def test_valid_map_names(name):
    assert valid_map_name(name)


@pytest.mark.parametrize('name', ['', '../etc', 'a/b', 'room 3', 'a' * 41, 'map.png', None])
def test_invalid_map_names(name):
    assert not valid_map_name(name)


def test_topic_status():
    assert topic_status(None) == 'missing'
    assert topic_status(0.2) == 'ok'
    assert topic_status(2.0) == 'stale'
    assert topic_status(10.0) == 'missing'


def test_encode_grid_unknown_is_255():
    assert encode_grid([-1, 0, 50, 100]) == bytes([255, 0, 50, 100])
    assert base64.b64decode(base64.b64encode(encode_grid([-1, 100]))) == bytes([255, 100])


def test_yaw_from_quaternion():
    half = math.radians(90) / 2
    assert math.degrees(yaw_from_quaternion(0, 0, math.sin(half), math.cos(half))) == pytest.approx(90)


def test_clamp_speed():
    assert clamp_speed(0.2, 0.05, 0.3) == 0.2
    assert clamp_speed('0.1', 0.05, 0.3) == 0.1
    assert clamp_speed(9, 0.05, 0.3) == 0.3
    assert clamp_speed(-1, 0.05, 0.3) == 0.05


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), 'fast', None, [0.1]])
def test_clamp_speed_rejects_non_numbers(bad):
    assert clamp_speed(bad, 0.05, 0.3) is None


def _scan(readings, count=360):
    """A full-circle scan, one reading per degree starting at 0 deg, all empty except `readings`."""
    ranges = [float('inf')] * count
    for deg, r in readings.items():
        ranges[deg] = r
    return dict(ranges=ranges, angle_min=0.0, angle_increment=2 * math.pi / count,
                range_min=0.15, range_max=12.0)


def test_radar_slices_ahead_and_left():
    out = scan_to_radar(**_scan({0: 1.0, 90: 2.5}), slices=4)
    assert out == [100, 250, 0, 0]          # ahead, left, behind, right


def test_radar_keeps_nearest_in_slice_and_centers_slice_zero():
    # 359 deg and 1 deg both fall in the slice centered straight ahead
    out = scan_to_radar(**_scan({359: 0.8, 1: 1.2}), slices=4)
    assert out == [80, 0, 0, 0]


def test_radar_turns_by_lidar_yaw():
    # LUCIA's lidar faces backwards: its 180 deg reading is straight ahead of the robot
    out = scan_to_radar(**_scan({180: 0.5}), yaw_offset=math.pi, slices=4)
    assert out == [50, 0, 0, 0]


def test_radar_drops_out_of_range_and_nan():
    out = scan_to_radar(**_scan({0: 0.05, 90: float('nan'), 180: 20.0}), slices=4)
    assert out == [0, 0, 0, 0]


def test_radar_nearest():
    assert radar_nearest([0, 0, 0, 0]) is None
    assert radar_nearest([100, 40, 0, 0]) == {'m': 0.4, 'deg': 90.0}
    assert radar_nearest([0, 0, 0, 30]) == {'m': 0.3, 'deg': -90.0}


@pytest.mark.parametrize('body, text', [
    ({'cmd': 'explore'}, 'explore'),
    ({'cmd': 'home'}, 'home'),
    ({'cmd': 'stop'}, 'stop'),
    ({'cmd': 'goto', 'x': 1.25, 'y': -0.5}, 'goto 1.250 -0.500'),
    ({'cmd': 'goto', 'x': '2', 'y': 0}, 'goto 2.000 0.000'),
])
def test_mission_text(body, text):
    assert mission_text(body) == text


@pytest.mark.parametrize('body', [
    None, [], {}, {'cmd': 'dance'}, {'cmd': 'goto'}, {'cmd': 'goto', 'x': 1},
    {'cmd': 'goto', 'x': 'nan', 'y': 0}, {'cmd': 'goto', 'x': 1e9, 'y': 0},
    {'cmd': 'explore; rm -rf /'},
])
def test_mission_text_rejects(body):
    assert mission_text(body) is None


def test_thin_path():
    pts = [(i, 0) for i in range(1000)]
    out = thin_path(pts, 100)
    assert len(out) == 100
    assert out[0] == (0, 0) and out[-1] == (999, 0)
    assert thin_path(pts[:5], 100) == pts[:5]


def test_rate_meter():
    m = RateMeter(window_s=2.0)
    for i in range(40):                 # 20 Hz for 2 s
        m.tick(i * 0.05)
    assert m.hz(1.95) == pytest.approx(20, abs=1)
    assert m.hz(10.0) == 0.0            # gone quiet


def test_trail_adds_points_and_distance():
    t = Trail(min_step_m=0.05)
    t.add(0.0, 0.0, 0.0)
    t.add(0.02, 0.0, 0.2)               # too small a step: no new point
    t.add(0.10, 0.0, 0.4)
    t.add(0.20, 0.0, 0.6)
    assert t.points == [(0.0, 0.0), (0.10, 0.0), (0.20, 0.0)]
    assert t.distance_m == pytest.approx(0.20)


def test_trail_ignores_position_jumps_for_distance():
    t = Trail(max_speed_mps=1.0)
    t.add(0.0, 0.0, 0.0)
    t.add(2.0, 0.0, 0.2)                # 10 m/s: slam_toolbox correction, not driving
    assert t.distance_m == 0.0
    assert len(t.points) == 2


def test_trail_reset_and_thinning_change_session():
    t = Trail(min_step_m=0.01, max_points=10)
    first = t.session
    for i in range(11):
        t.add(i * 0.1, 0.0, i * 1.0)
    assert len(t.points) <= 10 and t.points[-1] == (1.0, 0.0)
    assert t.session != first
    s = t.session
    t.reset()
    assert t.session != s and t.points == [] and t.distance_m == 0.0


def test_trail_ground_speed():
    t = Trail()
    assert t.ground_speed() is None
    for i in range(6):
        t.add(i * 0.03, 0.0, i * 0.2)   # 0.15 m/s
    assert t.ground_speed() == pytest.approx(0.15)


def test_mapped_area():
    assert mapped_area_m2([-1, 0, 10, 25, 26, 100], 0.05) == pytest.approx(3 * 0.0025)


def _encode_grid_loop(data):
    """The original per-cell rule, kept here to check the fast path against."""
    return bytes(255 if v < 0 else min(int(v), 100) for v in data)


def test_encode_grid_fast_path_matches_the_loop():
    import array
    import random
    every = list(range(-128, 128))                          # every value an int8 cell can hold
    rng = random.Random(4)
    big = [rng.choice((-1, -1, 0, 0, 0, 25, 26, 65, 100, 101, 127, -128)) for _ in range(50_000)]
    for cells in (every, big):
        expected = _encode_grid_loop(cells)
        assert encode_grid(array.array('b', cells)) == expected        # how rclpy hands it over
        assert encode_grid(cells) == expected                          # a plain list
        free = sum(1 for v in cells if 0 <= v <= 25) * 0.0025
        assert mapped_area_m2(array.array('b', cells), 0.05) == pytest.approx(free)
        assert mapped_area_m2(cells, 0.05) == pytest.approx(free)
    # Not int8: the plain loop decides, as before
    assert encode_grid([300, -5, 50.0]) == bytes([100, 255, 50])
    assert encode_grid(bytes([255, 7])) == bytes([100, 7])
    assert mapped_area_m2([0.5, 30, -1], 1.0) == pytest.approx(1.0)


def test_proc_parsers():
    assert parse_temp('46000\n') == 46.0
    assert parse_temp('') is None and parse_temp(None) is None
    assert parse_loadavg('1.11 1.04 0.89 1/1703 88071\n') == 1.11
    assert parse_loadavg('') is None
    mem = 'MemTotal:       1000 kB\nMemFree:  100 kB\nMemAvailable:    250 kB\n'
    assert parse_meminfo(mem) == pytest.approx(75.0)
    assert parse_meminfo('nothing') is None


def test_cpu_percent():
    a = cpu_times('cpu  100 0 100 800 0 0 0 0 0 0\ncpu0 1 2 3\n')
    b = cpu_times('cpu  150 0 150 900 0 0 0 0 0 0\n')
    assert a == (800, 1000) and b == (900, 1200)
    assert cpu_percent(a, b) == pytest.approx(50.0)
    assert cpu_percent(None, b) is None and cpu_percent(b, b) is None
    assert cpu_times('garbage') is None


def test_log_level_name():
    assert log_level_name(20) == 'INFO'
    assert log_level_name(40) == 'ERROR'
    assert log_level_name(7) == '7'


# ---- AutoResume (driving by hand pauses the mission, it carries on later) ----

def test_driving_by_hand_pauses_then_resumes_after_a_quiet_spell():
    r = AutoResume(3.0)
    assert r.drive('explore', moving=True, now=10.0) == 'pause'
    assert r.drive('paused', moving=True, now=11.0) is None      # still driving: countdown restarts
    assert r.drive('paused', moving=False, now=11.5) is None     # key let go: drive (stop) normally
    assert r.seconds_left(12.0) == pytest.approx(2.0)
    assert not r.due('paused', 13.9)
    assert r.due('paused', 14.0)
    assert not r.due('paused', 15.0)                             # only once
    assert r.seconds_left(15.0) is None


def test_let_go_while_the_mission_drives_is_ignored():
    r = AutoResume(3.0)
    assert r.drive('home', moving=False, now=1.0) == 'ignore'
    assert r.at is None


def test_stop_cancels_the_resume():
    r = AutoResume(3.0)
    r.drive('goto', moving=True, now=1.0)
    r.cancel()
    assert not r.due('paused', 10.0)


def test_no_resume_if_the_mission_moved_on():
    r = AutoResume(3.0)
    r.drive('explore', moving=True, now=1.0)
    assert not r.due('idle', 5.0)          # e.g. stopped from another page
    assert r.at is None


def test_driving_when_no_mission_runs_does_nothing():
    r = AutoResume(3.0)
    assert r.drive('idle', moving=True, now=1.0) is None
    assert r.drive(None, moving=True, now=1.0) is None           # mission node not running
    assert r.at is None


def test_auto_resume_off():
    r = AutoResume(0.0)
    assert r.drive('explore', moving=True, now=1.0) == 'pause'
    assert r.at is None and not r.due('paused', 100.0)


# ---- camera_url (the Jetson's stream address, typed on the page) ----------------

@pytest.mark.parametrize('typed, url', [
    ('192.168.1.20:8080', 'http://192.168.1.20:8080/stream.mjpg'),
    ('  http://192.168.1.20:8080/stream.mjpg ', 'http://192.168.1.20:8080/stream.mjpg'),
    ('http://jetson.local:8080/', 'http://jetson.local:8080/'),
    ('jetson.local', 'http://jetson.local/stream.mjpg'),
    ('http://10.0.0.5:8080/stream.mjpg?overlay=1', 'http://10.0.0.5:8080/stream.mjpg?overlay=1'),
    ('', ''),
])
def test_camera_url_fills_in_the_rest(typed, url):
    assert camera_url(typed) == url


@pytest.mark.parametrize('typed, says', [
    ('https://10.0.0.5:8080/', 'http://'),
    ('file:///etc/passwd', 'http://'),
    ('http://user:pw@10.0.0.5:8080/', 'password'),
    ('10.0.0.5:99999', 'port'),
    ('10.0.0.5:abc', 'port'),
    ('http://exa mple:8080/', 'address'),
    ('x' * 201, 'too long'),
])
def test_camera_url_refuses(typed, says):
    with pytest.raises(ValueError) as e:
        camera_url(typed)
    assert says in str(e.value)
