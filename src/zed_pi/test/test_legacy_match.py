"""
arm_signs.py and outputs.py are copies of parts of the Jetson's follow_sender.py
(docs/jetson-deployment/Scripts, the legacy reference). While that file is in the
repo, check they still give the same answers, so the Pi and the Jetson send the
page the same thing. Skipped if it's gone.
"""

import itertools
import json
import math

import pytest

import arm_signs
import outputs
import people

ethan = pytest.importorskip('follow_sender')


def poses():
    """POSE_18 points with the wrists and head at many heights, some missing."""
    nan = float('nan')
    for right_y, left_y, head_y, eyes in itertools.product(
            (50.0, 180.0, 187.9, 188.1, 200.0, 400.0, nan), (50.0, 188.0, 300.0, nan),
            (200.0, 150.0, nan), (True, False)):
        points = [(100.0, 300.0)] * 18
        points[arm_signs.NOSE] = (100.0, head_y)
        points[arm_signs.RIGHT_EYE] = (95.0, head_y - 10.0) if eyes else (nan, nan)
        points[arm_signs.LEFT_EYE] = (105.0, head_y - 10.0) if eyes else None
        points[arm_signs.RIGHT_WRIST] = (80.0, right_y)
        points[arm_signs.LEFT_WRIST] = (120.0, left_y)
        yield points
    yield None
    yield [(1.0, 2.0)] * 3          # too few points


def test_constants_match():
    assert arm_signs.HOLD_SECONDS == ethan.SIGN_HOLD_SECONDS
    assert arm_signs.COOLDOWN_SECONDS == ethan.SIGN_COOLDOWN_SECONDS
    assert arm_signs.REPEAT_MESSAGES == ethan.SIGN_REPEAT_MESSAGES
    assert arm_signs.CLEAR_MARGIN_PIXELS == ethan.SIGN_CLEAR_MARGIN_PIXELS
    assert (arm_signs.NOSE, arm_signs.RIGHT_WRIST, arm_signs.LEFT_WRIST, arm_signs.RIGHT_EYE, arm_signs.LEFT_EYE) == \
        (ethan.NOSE, ethan.RIGHT_WRIST, ethan.LEFT_WRIST, ethan.RIGHT_EYE, ethan.LEFT_EYE)
    assert people.SKELETON_BONES == ethan.SKELETON_BONES


def test_sign_rule_matches():
    for points in poses():
        for margin in (0.0, 6.5, 12.0):
            assert arm_signs.classify_arm_sign(points, margin) == ethan.classify_arm_sign(points, margin)


def test_sign_detector_matches():
    sequence = list(poses())
    ours, theirs = arm_signs.SignDetector(), ethan.SignDetector()
    t = 0.0
    for step in range(400):
        points = sequence[(step // 7) % len(sequence)]      # each pose held for 7 pictures
        person = step % 3
        t += 0.1
        assert ours.update(person, points, t) == theirs.update(person, points, t), step


def test_messages_match():
    record = outputs.person_record(3, (2.004, -0.5049, math.pi), 97.456)
    assert record == ethan._person_record(3, (2.004, -0.5049, math.pi), 97.456)
    sign = {'id': 3, 'kind': 'follow'}
    ours = json.dumps(outputs.message(7, [record], sign), separators=(',', ':'))
    assert ours == json.dumps(ethan._message(7, [record], sign), separators=(',', ':'))
