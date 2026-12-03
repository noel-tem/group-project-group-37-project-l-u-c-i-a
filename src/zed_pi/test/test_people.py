"""MediaPipe's landmarks in follow_sender.py's layout, Ethan's sign rule on them (arm_signs.py), and the tracker."""

import math
from types import SimpleNamespace

import arm_signs
import people


def mark(x, y, visibility=0.99):
    return SimpleNamespace(x=x, y=y, z=0.0, visibility=visibility, presence=0.99)


def standing(right_wrist_up=False, left_wrist_up=False, hips=True):
    """33 MediaPipe landmarks (0..1 across the picture) of someone facing the camera."""
    marks = [mark(0.5, 0.6) for _ in range(33)]
    marks[0] = mark(0.50, 0.20)                     # nose
    marks[2], marks[5] = mark(0.52, 0.18), mark(0.48, 0.18)   # left eye, right eye
    marks[7], marks[8] = mark(0.54, 0.19), mark(0.46, 0.19)   # left ear, right ear
    marks[11], marks[12] = mark(0.58, 0.30), mark(0.42, 0.30)  # left shoulder, right shoulder (person's own)
    marks[13], marks[14] = mark(0.62, 0.42), mark(0.38, 0.42)  # elbows
    marks[15] = mark(0.62, 0.05 if left_wrist_up else 0.52)    # left wrist
    marks[16] = mark(0.38, 0.05 if right_wrist_up else 0.52)   # right wrist
    vis = 0.99 if hips else 0.1
    marks[23], marks[24] = mark(0.56, 0.60, vis), mark(0.44, 0.60, vis)   # hips
    return marks


def test_layout_matches_follow_sender():
    points = people.to_pose18(standing(), 1280, 720)
    assert len(points) == 18
    assert points[arm_signs.NOSE] == (0.5 * 1280, 0.2 * 720)
    assert points[arm_signs.RIGHT_WRIST] == (0.38 * 1280, 0.52 * 720)     # MediaPipe 16
    assert points[arm_signs.LEFT_WRIST] == (0.62 * 1280, 0.52 * 720)      # MediaPipe 15
    assert points[arm_signs.RIGHT_EYE] == (0.48 * 1280, 0.18 * 720)       # MediaPipe 5
    assert points[arm_signs.LEFT_EYE] == (0.52 * 1280, 0.18 * 720)        # MediaPipe 2
    assert points[people.RIGHT_SHOULDER] == (0.42 * 1280, 0.30 * 720)
    neck = points[people.NECK]
    assert math.isclose(neck[0], 640.0) and math.isclose(neck[1], 0.30 * 720)


def test_unsure_points_are_missing():
    marks = standing()
    marks[16] = mark(0.38, 0.52, visibility=0.2)
    marks[12] = mark(0.42, 0.30, visibility=0.1)
    points = people.to_pose18(marks, 1280, 720)
    assert not people.is_point(points[arm_signs.RIGHT_WRIST])
    assert not people.is_point(points[people.RIGHT_SHOULDER])
    assert not people.is_point(points[people.NECK])      # needs both shoulders


def test_ethans_sign_rule_on_mediapipe_points():
    margin = arm_signs.CLEAR_MARGIN_PIXELS
    one = people.to_pose18(standing(right_wrist_up=True), 1280, 720)
    both = people.to_pose18(standing(right_wrist_up=True, left_wrist_up=True), 1280, 720)
    none = people.to_pose18(standing(), 1280, 720)
    assert arm_signs.classify_arm_sign(one, margin) == 'follow'
    assert arm_signs.classify_arm_sign(both, margin) == 'stop'
    assert arm_signs.classify_arm_sign(none, margin) is None


def test_sign_fires_after_being_held():
    detector = arm_signs.SignDetector()
    up = people.to_pose18(standing(left_wrist_up=True), 1280, 720)
    assert detector.update(1, up, 0.0) is None
    assert detector.update(1, up, 0.5) is None
    assert detector.update(1, up, 1.05) == 'follow'


def test_where_distance_is_measured():
    full = people.distance_points(people.to_pose18(standing(), 1280, 720))
    assert len(full) == 3                                   # torso, chest, nose
    torso_x, torso_y = full[0]
    assert math.isclose(torso_x, 640.0) and math.isclose(torso_y, 0.45 * 720)
    no_hips = people.distance_points(people.to_pose18(standing(hips=False), 1280, 720))
    assert len(no_hips) == 2                                # chest first
    chest_x, chest_y = no_hips[0]
    assert math.isclose(chest_x, 640.0) and chest_y > 0.30 * 720
    nobody = [(people.NAN, people.NAN)] * 18
    assert people.distance_points(nobody) == []
    assert people.center(nobody) is None


def test_confidence_is_0_to_100():
    assert 98.0 < people.confidence(standing()) <= 100.0


def test_tracker_keeps_ids_while_people_move():
    tracker = people.Tracker(max_jump=100)
    assert tracker.assign([(100, 100), (600, 100)], 0.0) == [1, 2]
    assert tracker.assign([(620, 110), (110, 105)], 0.1) == [2, 1]     # order in the picture doesn't matter
    assert tracker.assign([(115, 100), (1000, 100)], 0.2) == [1, 3]    # far from anyone seen: new id
    assert tracker.assign([(130, 100), None], 0.3) == [1, 4]


def test_tracker_forgets():
    tracker = people.Tracker(max_jump=100, forget_s=1.0)
    assert tracker.assign([(100, 100)], 0.0) == [1]
    assert tracker.assign([(100, 100)], 0.9) == [1]
    assert tracker.assign([(100, 100)], 2.5) == [2]


def test_tracker_gives_each_id_once():
    tracker = people.Tracker(max_jump=100)
    tracker.assign([(100, 100)], 0.0)
    assert tracker.assign([(105, 100), (95, 100)], 0.1) in ([1, 2], [2, 1])
