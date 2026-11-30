"""
The arm signs: one arm raised above the head = follow, both = stop, held about
a second by the same person. Ethan's rule from the Jetson's follow_sender.py
(docs/jetson-deployment/Scripts, kept there as the Jetson's reference copy),
copied here unchanged so the ZED code on the Pi doesn't load the Jetson
script. test/test_legacy_match.py checks the two still agree.

Points are the ZED SDK's POSE_18 layout in pixels (people.py builds them from
MediaPipe); y grows downward. Standard library only, tested on its own.
"""

import math

HOLD_SECONDS = 1.0              # a sign counts once it's been held this long
COOLDOWN_SECONDS = 2.0          # then the same person's signs are ignored this long
REPEAT_MESSAGES = 4             # a fired sign is sent in this many messages in a row (UDP can drop one)
CLEAR_MARGIN_PIXELS = 12.0      # how far above the head a wrist must be, at HD720; scale to the picture height

NOSE = 0
RIGHT_WRIST = 4
LEFT_WRIST = 7
RIGHT_EYE = 14
LEFT_EYE = 15


def _xy(point):
    try:
        x = float(point[0])
        y = float(point[1])
    except (IndexError, KeyError, TypeError, ValueError):
        try:
            x = float(point.x)
            y = float(point.y)
        except (AttributeError, TypeError, ValueError):
            return None
    if not math.isfinite(x) or not math.isfinite(y):
        return None
    return x, y


def classify_arm_sign(keypoints, clear_margin_pixels=CLEAR_MARGIN_PIXELS):
    """'follow', 'stop' or None for one person's POSE_18 points in this picture."""
    if keypoints is None:
        return None
    try:
        head_points = [_xy(keypoints[index]) for index in (NOSE, RIGHT_EYE, LEFT_EYE)]
        right_wrist = _xy(keypoints[RIGHT_WRIST])
        left_wrist = _xy(keypoints[LEFT_WRIST])
    except (IndexError, KeyError, TypeError):
        return None
    valid_head_points = [point for point in head_points if point is not None]
    if not valid_head_points:
        return None
    if right_wrist is None or left_wrist is None:
        return None
    head_y = min(point[1] for point in valid_head_points)
    right_up = right_wrist[1] < head_y - clear_margin_pixels
    left_up = left_wrist[1] < head_y - clear_margin_pixels
    if right_up and left_up:
        return 'stop'
    if right_up != left_up:
        return 'follow'
    return None


class SignDetector:
    """Per person id: a sign fires once it's been held hold_seconds, then that person is ignored for cooldown_seconds."""

    def __init__(self, hold_seconds=HOLD_SECONDS, cooldown_seconds=COOLDOWN_SECONDS,
                 clear_margin_pixels=CLEAR_MARGIN_PIXELS):
        self.hold_seconds = float(hold_seconds)
        self.cooldown_seconds = float(cooldown_seconds)
        self.clear_margin_pixels = float(clear_margin_pixels)
        self._states = {}

    def update(self, person_id, keypoints, timestamp):
        """The sign that fires now ('follow' / 'stop'), or None."""
        now = float(timestamp)
        kind = classify_arm_sign(keypoints, self.clear_margin_pixels)
        state = self._states.setdefault(int(person_id),
                                        {'candidate': None, 'started': None, 'cooldown_until': 0.0})
        if now < state['cooldown_until']:
            return None
        if kind is None:
            state['candidate'] = None
            state['started'] = None
            return None
        if state['candidate'] != kind:
            state['candidate'] = kind
            state['started'] = now
            return None
        if now - state['started'] >= self.hold_seconds:
            state['candidate'] = None
            state['started'] = None
            state['cooldown_until'] = now + self.cooldown_seconds
            return kind
        return None
