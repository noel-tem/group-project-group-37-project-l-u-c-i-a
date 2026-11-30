"""Which ToF readings are obstacles for Nav2's map, and which show free space.
No ROS imports, so it can be tested on its own.

Why: the lidar (30.5 cm up) can't see anything lower, and the ToF sensors
(25.4 cm up, level) lose a low object from view as the robot gets close
(zones.py). Put on Nav2's map in a layer of their own (nav2.yaml `tof_layer`),
a low object seen further out stays marked after it drops out of view, and
Nav2 plans around it.

Each zone gives one point, in the sensor's own frame (zones.sensor_point):
- an obstacle: something within mark_max_mm that isn't the floor and isn't
  higher than z_max_m (it would pass under);
- free space up to that point: the floor, anything further away, or nothing
  in range (then free up to free_max_mm). Nav2 clears its map along the line
  to these, but only from raytrace_min_range (0.7 m) out, so a low object that
  dropped out of view close to the robot isn't wiped.

The floor: on the robot each sensor sees it only in its bottom row (tof_check
on open floor, 2026-11-10): left about 70 cm, middle 63, right 55 (the bracket
isn't perfectly level). A bottom-row reading at least floor_margin_mm shorter
than that zone's floor is something on the floor; otherwise it's the floor.

At 8 x 8 (since 2026-11-29) the same band of view is two rows, the bottom two,
so their floor distances are 16 values per sensor (FLOOR_MM_8X8), measured the
same way. Until they are, the floor counts as an obstacle at 8 x 8 (on the
page's radar and in tof_layer, which is off by default): keep "Low obstacles on
the map" off until then.
"""
from lucia_tof import zones

# Bottom-row floor distances (mm, image order) at 4 x 4, medians from tof_check
# on open floor, 2026-11-10. tof.yaml can override them; re-measure if the
# bracket moves.
FLOOR_MM = {
    'left': [713, 699, 698, 711],
    'middle': [633, 606, 648, 643],
    'right': [550, 534, 550, 560],
}

# The same at 8 x 8: the bottom two rows, 16 values per sensor (image order).
# Not measured yet: tof_check prints them ready to paste here.
FLOOR_MM_8X8 = {}


def floor_for(name, side):
    """A sensor's floor distances for frames of side x side zones, or None if
    they aren't known."""
    return (FLOOR_MM if side == 4 else FLOOR_MM_8X8).get(name)


def zone_kind(index, d, floor_row_mm, mount_z, min_mm=20, mark_max_mm=1000,
              floor_margin_mm=100, z_max_m=0.45, radial=False, side=zones.SIDE):
    """What one zone's reading (mm, image order) is:
    'none' (nothing in range, or a glitch), 'floor', 'obstacle' (within
    mark_max_mm and low enough to hit), 'high' (higher than the robot: it
    passes under) or 'far' (further than mark_max_mm). floor_row_mm: the
    floor distances of the bottom row(s), as many values as they have zones
    (4 at 4 x 4, 16 at 8 x 8), or None if unknown."""
    if d < min_mm:
        return 'none'
    if floor_row_mm is not None:
        bottom = side * side - len(floor_row_mm)
        if index >= bottom and d >= floor_row_mm[index - bottom] - floor_margin_mm:
            return 'floor'
    if d > mark_max_mm:
        return 'far'
    if mount_z + zones.sensor_point(index, d / 1000.0, radial, side)[2] > z_max_m:
        return 'high'
    return 'obstacle'


def classify(image_mm, floor_row_mm, mount_z, min_mm=20, mark_max_mm=1000,
             free_max_mm=1500, floor_margin_mm=100, z_max_m=0.45, radial=False):
    """One frame (16 or 64 distances in mm, image order, -1 = no reading) ->
    (obstacles, free): lists of (x, y, z) in the sensor's frame.
    floor_row_mm: the bottom row(s)' floor distances (floor_for), or None if
    unknown (then those rows are treated like the others)."""
    side = zones.side_of(len(image_mm))
    obstacles, free = [], []
    for i, d in enumerate(image_mm):
        kind = zone_kind(i, d, floor_row_mm, mount_z, min_mm, mark_max_mm, floor_margin_mm, z_max_m, radial, side)
        if kind == 'obstacle':
            obstacles.append(zones.sensor_point(i, d / 1000.0, radial, side))
        elif kind == 'none':                 # free up to free_max_mm
            free.append(zones.sensor_point(i, free_max_mm / 1000.0, radial, side))
        else:                                # floor, far, high: free up to the reading
            free.append(zones.sensor_point(i, min(d, free_max_mm) / 1000.0, radial, side))
    return obstacles, free


def radar_points(image_mm, floor_row_mm, mount, min_mm=20, mark_max_mm=1000,
                 floor_margin_mm=100, z_max_m=0.45, radial=False):
    """For the web page's radar: [(x, y, kind)] in base_link (m) for every
    zone with a reading, kind as zone_kind."""
    side = zones.side_of(len(image_mm))
    out = []
    for i, d in enumerate(image_mm):
        kind = zone_kind(i, d, floor_row_mm, mount.z, min_mm, mark_max_mm, floor_margin_mm, z_max_m, radial, side)
        if kind != 'none':
            x, y, _ = zones.zone_point(i, d / 1000.0, mount, radial, side)
            out.append((round(x, 3), round(y, 3), kind))
    return out


def pack_xyz(points):
    """Points as the bytes of a PointCloud2 with float32 x, y, z fields
    (little-endian, 12 bytes a point)."""
    import struct
    flat = [c for p in points for c in p]
    return struct.pack('<{}f'.format(len(flat)), *flat)
