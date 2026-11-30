"""
People in the ZED's left picture, from MediaPipe Pose's landmarks, put in the
layout Ethan's follow_sender.py works with (the ZED SDK's POSE_18), so his
sign rule and skeleton drawing work unchanged. Plus a small tracker that keeps
each person's id from one picture to the next: a sign has to be held for about
a second by the same person.

No camera, MediaPipe or OpenCV needed here (unit-tested on its own).
"""

import math

NAN = float('nan')

# POSE_18 index -> MediaPipe Pose landmark (it has 33). None = the neck, which
# MediaPipe doesn't have: the middle of the two shoulders. Left and right are
# the person's own in both.
POSE18_FROM_MEDIAPIPE = (
    0,              # 0 nose
    None,           # 1 neck
    12, 14, 16,     # 2-4 right shoulder, elbow, wrist
    11, 13, 15,     # 5-7 left shoulder, elbow, wrist
    24, 26, 28,     # 8-10 right hip, knee, ankle
    23, 25, 27,     # 11-13 left hip, knee, ankle
    5, 2,           # 14, 15 right eye, left eye
    8, 7,           # 16, 17 right ear, left ear
)
MEDIAPIPE_RIGHT_SHOULDER = 12
MEDIAPIPE_LEFT_SHOULDER = 11

# Lines drawn between POSE_18 points for the skeleton on the video (as follow_sender.py draws them)
SKELETON_BONES = (
    (0, 1),
    (1, 2), (2, 3), (3, 4),
    (1, 5), (5, 6), (6, 7),
    (1, 8), (8, 9), (9, 10),
    (1, 11), (11, 12), (12, 13),
    (0, 14), (14, 16),
    (0, 15), (15, 17),
)

NOSE = 0
NECK = 1
RIGHT_SHOULDER = 2
LEFT_SHOULDER = 5
RIGHT_HIP = 8
LEFT_HIP = 11
TORSO = (RIGHT_SHOULDER, LEFT_SHOULDER, RIGHT_HIP, LEFT_HIP)


def is_point(point):
    """True for an (x, y) with both numbers finite (not a missing point)."""
    return (point is not None and len(point) >= 2
            and math.isfinite(point[0]) and math.isfinite(point[1]))


def _mean(points):
    return (sum(p[0] for p in points) / len(points),
            sum(p[1] for p in points) / len(points))


def to_pose18(landmarks, width, height, min_visibility=0.5):
    """
    One person's MediaPipe landmarks (x, y from 0 to 1 across the picture, and
    a visibility each) as 18 (x, y) points in pixels of a width x height
    picture; (nan, nan) for a point MediaPipe isn't sure it sees.
    """
    def point(index):
        lm = landmarks[index]
        visibility = 1.0 if lm.visibility is None else lm.visibility
        if lm.x is None or lm.y is None or visibility < min_visibility:
            return (NAN, NAN)
        return (lm.x * width, lm.y * height)

    points = []
    for index in POSE18_FROM_MEDIAPIPE:
        if index is None:
            right = point(MEDIAPIPE_RIGHT_SHOULDER)
            left = point(MEDIAPIPE_LEFT_SHOULDER)
            points.append(((right[0] + left[0]) / 2, (right[1] + left[1]) / 2))   # nan if either is
        else:
            points.append(point(index))
    return points


def confidence(landmarks):
    """How sure MediaPipe is of this person, 0-100 like the ZED SDK's: the torso's average visibility."""
    values = [landmarks[i].visibility for i in (11, 12, 23, 24)
              if landmarks[i].visibility is not None]
    return 100.0 * sum(values) / len(values) if values else 0.0


def center(points):
    """Where the person is in the picture, for telling people apart: the neck, else the middle of what's visible."""
    if is_point(points[NECK]):
        return points[NECK]
    visible = [p for p in points if is_point(p)]
    return _mean(visible) if visible else None


def distance_points(points):
    """
    Where to measure how far away the person is, best first: the middle of the
    torso, the chest (below the neck, for someone close enough that the hips are
    out of the picture), the nose.
    """
    spots = []
    torso = [points[i] for i in TORSO if is_point(points[i])]
    if len(torso) >= 3:
        spots.append(_mean(torso))
    right, left = points[RIGHT_SHOULDER], points[LEFT_SHOULDER]
    if is_point(right) and is_point(left):
        across = math.hypot(right[0] - left[0], right[1] - left[1])
        spots.append(((right[0] + left[0]) / 2, (right[1] + left[1]) / 2 + 0.4 * across))
    if is_point(points[NOSE]):
        spots.append(points[NOSE])
    return spots


class Tracker:
    """
    Gives each person an id that stays the same while they stay in view. Each
    picture's people are matched to the last ones seen, nearest first, if they
    moved less than max_jump pixels; anyone else gets a new id. Someone not
    seen for forget_s seconds is forgotten.
    """

    def __init__(self, max_jump, forget_s=1.0):
        self.max_jump = float(max_jump)
        self.forget_s = float(forget_s)
        self._tracks = {}           # id -> (x, y, time last seen)
        self._next_id = 1

    def assign(self, centers, now):
        """Ids for this picture's people (their centers, None if unknown), in the same order."""
        for track_id in [t for t, (_, _, seen) in self._tracks.items() if now - seen > self.forget_s]:
            del self._tracks[track_id]
        pairs = []
        for i, c in enumerate(centers):
            if c is None:
                continue
            for track_id, (x, y, _) in self._tracks.items():
                jump = math.hypot(c[0] - x, c[1] - y)
                if jump <= self.max_jump:
                    pairs.append((jump, i, track_id))
        pairs.sort()
        ids = [None] * len(centers)
        taken = set()
        for _, i, track_id in pairs:
            if ids[i] is None and track_id not in taken:
                ids[i] = track_id
                taken.add(track_id)
        for i, c in enumerate(centers):
            if ids[i] is None:
                ids[i] = self._next_id
                self._next_id += 1
            if c is not None:
                self._tracks[ids[i]] = (c[0], c[1], now)
        return ids
