"""Where each ToF zone's reading is on the robot, and whether it's in the
robot's way. No ROS imports, so it can be tested on its own.

Robot frame (base_link): x forward, y to the robot's left, z up from the floor,
origin at the middle of the Roomba (between its wheels).

Each VL53L5CX sees 45 x 45 degrees in 4 x 4 zones of 11.25 degrees, or 8 x 8
zones of 5.625 degrees (src/pico2/main.py TOF_SIDE; 8 x 8 since 2026-11-29).
Zones are in image order (row 0 at the top, column 0 on the sensor's own left),
the order tof_node publishes after flip_h / flip_v. Functions that take one
zone's index also take `side` (4 or 8); the ones that take a whole frame tell it
from the frame's length.

Where the sensors are (Christian, 2026-11-10: bracket drawing and tape
measure): all three 25.4 cm (10 in) up, level. The middle one faces straight
ahead, 7.6 cm (3 in) behind the front of the Roomba (34 cm across), on the
centerline. The bracket is a trapezoid: 40 mm at the back, a 25 mm front face
(middle sensor) and two 25 mm side faces at 72.5 degrees from straight ahead
(left and right sensors), so those sit 1.6 cm to the side of the middle one
and 1.2 cm behind it.
"""
import math
from collections import namedtuple

FOV_DEG = 45.0
SIDE = 4                        # the default side for functions given one zone
ZONE_DEG = FOV_DEG / SIDE       # at 4 x 4


def side_of(zone_count):
    """4 for a 16-zone frame, 8 for 64."""
    side = int(round(math.sqrt(zone_count)))
    if side * side != zone_count:
        raise ValueError('a frame has 16 or 64 zones, not {}'.format(zone_count))
    return side

Mount = namedtuple('Mount', 'x y z yaw_deg')
Mount.__doc__ = """Where a sensor is on the robot (m, base_link) and which way
it faces (degrees, + = toward the robot's left)."""

ROOMBA_FRONT_M = 0.17           # front of the Roomba from its middle (34 cm across)
_MIDDLE_X = ROOMBA_FRONT_M - 0.076
_SIDE_BACK = 0.0119             # side faces' middles, behind the front face (bracket drawing)
_SIDE_OUT = 0.01625

MOUNTS = {
    'left': Mount(_MIDDLE_X - _SIDE_BACK, _SIDE_OUT, 0.254, 72.5),
    'middle': Mount(_MIDDLE_X, 0.0, 0.254, 0.0),
    'right': Mount(_MIDDLE_X - _SIDE_BACK, -_SIDE_OUT, 0.254, -72.5),
}

# Distance correction per sensor, from tape-measure checks
# (docs/setup/tof-accuracy-test.md): real distance = offset_mm + scale * reading,
# both in mm. Used only where it brings a reading closer, never farther: for the
# stop, thinking something is closer than it is is the safe mistake (it stops a
# little early). The stop counts a zone as read or as corrected (in_the_way), so a
# correction can add stops but never remove one. (0.0, 1.0) = no correction. tof.yaml can override them
# (correction_<name>: [offset_mm, scale]).
#
# middle (2026-11-29, Christian: flat cabinet door square in front, tape from the
# sensor's face, 6 / 12 / 18 / 24 / 30 in, means of the valid middle four zones):
# read 212 / 345 / 492 / 610 / 756 mm for 152 / 305 / 457 / 610 / 762 mm, i.e.
# about 6 cm too long at 15 cm, right from about 60 cm. The line fits all five
# within 1 cm. Readings from 686 mm up are left as they are. The same sensor
# read about 1.5 cm differently after the Pico restarted, so expect +-1.5 cm.
CORRECTION = {
    'left': (0.0, 1.0),         # not measured yet
    'middle': (-86.5, 1.126),
    'right': (0.0, 1.0),        # not measured yet
}
NO_CORRECTION = (0.0, 1.0)


def corrected_mm(d, correction):
    """One zone's reading (mm) with its sensor's correction: never farther than
    it read, never below 0. -1 (no reading) stays -1."""
    if d < 0 or correction is None:
        return d
    offset, scale = correction
    return max(0, min(d, int(round(offset + scale * d))))


StopBox = namedtuple('StopBox', 'front ahead half_width z_min z_max')
StopBox.__doc__ = """The space the robot would drive into next (m, base_link):
x from `front` to `front + ahead`, |y| up to `half_width`, z from `z_min` (above
that is not the floor) to `z_max` (higher than the robot, so it passes under)."""


def zone_angles(index, side=SIDE):
    """(azimuth, elevation) in degrees of a zone's middle, in image order:
    + azimuth = the sensor's left, + elevation = up."""
    row, col = divmod(index, side)
    zone_deg = FOV_DEG / side
    mid = (side - 1) / 2.0
    return (mid - col) * zone_deg, (mid - row) * zone_deg


def sensor_point(index, distance_m, radial=False, side=SIDE):
    """The point a zone's reading came from, in the sensor's own frame
    (x straight out of its face, y to its left, z up).

    radial: the reading is the distance along the zone's line of sight;
    otherwise (the default) it's measured straight out from the sensor's face.
    On the robot (2026-11-10, facing a wall) the corner zones read no longer
    than the middle ones, so straight out; it matters little this close.
    """
    az, el = (math.radians(a) for a in zone_angles(index, side))
    if radial:
        return (distance_m * math.cos(el) * math.cos(az),
                distance_m * math.cos(el) * math.sin(az),
                distance_m * math.sin(el))
    return distance_m, distance_m * math.tan(az), distance_m * math.tan(el)


def zone_point(index, distance_m, mount, radial=True, side=SIDE):
    """The point a zone's reading came from, in base_link (x, y, z)."""
    fwd, left, up = sensor_point(index, distance_m, radial, side)
    yaw = math.radians(mount.yaw_deg)
    return (mount.x + fwd * math.cos(yaw) - left * math.sin(yaw),
            mount.y + fwd * math.sin(yaw) + left * math.cos(yaw),
            mount.z + up)


def in_box(point, box):
    x, y, z = point
    return (box.front <= x <= box.front + box.ahead and abs(y) <= box.half_width
            and box.z_min <= z <= box.z_max)


def in_the_way(distances_mm, mount, box, min_mm=20, radial=True, correction=None):
    """True if any believable reading (>= min_mm, as it came from the sensor) of
    this frame is in the box, as read or with its sensor's correction
    (corrected_mm; None = as read only). Either one counts, so the correction
    can only add stops, never take one away: below the distances it was
    measured at, it could otherwise move something real behind the Roomba's
    front, out of the box. distances_mm in image order, -1 = no reading."""
    side = side_of(len(distances_mm))
    for i, d in enumerate(distances_mm):
        if d < min_mm:
            continue
        if in_box(zone_point(i, d / 1000.0, mount, radial, side), box):
            return True
        c = corrected_mm(d, correction)
        if c != d and in_box(zone_point(i, c / 1000.0, mount, radial, side), box):
            return True
    return False
