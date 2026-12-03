# ToF accuracy test

How well do the three VL53L5CX sensors measure, before and after the Pico update
of 2026-11-29 (branch `refactor`, `src/pico2/main.py`):

1. **Zones marked "valid, large pulse" (target status 9) are kept.** Before, only
   status 5 counted, so those readings became "nothing there". ST's user manual
   for the sensor counts both as fully valid.
2. **Each zone reports the closest thing it sees** instead of the strongest. A
   thin or dark object in front of a bright wall no longer loses to the wall.
3. **The Pico reports every 30 s how often each target status came up**, one
   `zone status` line per report.

The robot doesn't drive in this test, but for Parts A and C it has to be **off
the dock**: a Roomba docks nose-first, so the dock sits right in front of the
sensors. Loading the update (Part B) can happen on the dock. It needs the Pi and
the sensor Pico on, and **mapping stopped** (Stop mapping on the page):
`tof_check` and `mpremote` each need the Pico to themselves.

You'll need a tape measure, a flat board at least 40 cm tall and 35 cm wide (a
big cardboard box side works), and a thin dark object: a black cable, a chair
leg, or a black shoe.

## How to read a sensor

From an SSH session on the Pi:

```bash
docker exec -it lucia_ros2 bash
ros2 run lucia_tof tof_check --seconds 40
```

While it runs, twice a second: each sensor's nearest reading and `NEAR` when
the stop would trigger. At the end, for each sensor: frames/s, how many of the
16 zones saw something, frames with a glitch, and its **4×4 grid**, each zone's
median in mm (row 0 at the top, column 0 on the sensor's own left, `-1` = no
reading). The **middle four zones** (rows 1–2, columns 1–2) look straight out
from the sensor. Then the IMU's rate, and what the Pico said, including the
`zone status` line (after the update; 40 s catches at least one).

**Distances are straight out from the sensor's face**, not along each zone's
line of sight. So hold the board flat and square to the sensor, and measure
from the sensor's front face to the board.

## Part A: before the update (the Pico's current program)

1. **Floor, nothing in front** (a clear meter in front of the robot): run
   `tof_check`. Write down each sensor's **bottom row**. On 2026-11-10 it was
   about left 700, middle 630, right 550 mm.
2. **Board at known distances**, in front of the **middle** sensor: 15, 25, 40, 60
   and 100 cm. For each, run `tof_check --seconds 10` and write down the middle
   four zones of the middle sensor's grid. Then the same for the **left** and
   **right** sensors: they face 72.5° out to each side, so hold the board square
   to that sensor, not to the robot.
3. **Thin dark object in front of a wall**: the board or a wall about 80 cm in
   front of the middle sensor, the thin dark object 30 cm in front of it, in the
   middle. Write down the middle sensor's middle four zones, and whether the live
   line shows about 300 mm or about 800 mm.
4. **Hand test**: a hand about 15 cm in front of each sensor in turn. Only that
   sensor should say `NEAR`.

## Part B: load the update onto the Pico

On the Pi itself, **not** in the container, with mapping stopped. First keep a
copy of what's on the Pico now, so you can go back:

```bash
cd ~/repos/group-project-group-37-project-l-u-c-i-a     # on refactor (git log --oneline -1)
git submodule update --init
M="mpremote connect /dev/imu"
$M fs cp :main.py ~/pico_main_before_2026-11-29.py      # the backup
```

Then load it (the same steps as `src/pico2/README.md`; "exists" errors are fine):

```bash
$M fs mkdir :lib; $M fs mkdir :lib/imu; $M fs mkdir :lib/vl53l5cx
$M fs cp src/imu/bno08x.py :lib/imu/bno08x.py + fs cp src/imu/i2c.py :lib/imu/i2c.py
$M fs cp vl53l5cx/vl53l5cx/__init__.py :lib/vl53l5cx/__init__.py + fs cp vl53l5cx/vl53l5cx/_config_file.py :lib/vl53l5cx/_config_file.py
$M fs cp vl53l5cx/vl53l5cx/mp.py :lib/vl53l5cx/mp.py + fs cp vl53l5cx/vl53l5cx/vl_fw_config.bin :lib/vl53l5cx/vl_fw_config.bin
$M fs cp src/pico2/main.py :main.py + reset
```

If `mpremote` hangs because the Pico is busy streaming, press Ctrl+C, replug the
Pico and try again right away.

This is also the first time the repo's newer Pico program runs on the robot. It
finds the IMU at either address and keeps going if a ToF sensor is missing. So
check it before mapping:

```bash
docker exec -it lucia_ros2 bash
ros2 run lucia_tof tof_check --seconds 40
```

- Each sensor about **60 frames/s**, the IMU about **88 readings/s** or more (as
  before), damaged packets 0.
- The Pico's messages include `zone status, last 30 s (kept: 5/9): left 5:… |
  middle … | right …`: the counts of each target status per sensor. (The
  `target order closest` lines come at the Pico's startup, so they show in the
  mapping logs, or when `tof_check` runs right after a reset.)

**To go back** to the old program: `$M fs cp ~/pico_main_before_2026-11-29.py :main.py + reset`.

## Part C: after the update

Repeat Part A, steps 1–4, with everything in the same places. Also keep one
`zone status` line from a run with nothing close, and one with the hand at 15 cm.

Then start mapping as usual and check the page: the ToF light is green, the
radar shows the three fans, and Logs has a `pico: # zone status …` line every 30 s.

## Results so far

**2026-11-29**, middle sensor, a flat cabinet door square in front of it, tape from
the sensor's face (Part A, before the Pico update; the update didn't change these
readings: the same zones read the same before and after it):

| Board at | Tape (mm) | Middle four zones (mm) | Mean | Difference |
|---|---|---|---|---|
| 6 in | 152 | 199 215 -1 221 | 212 | +60 |
| 12 in | 305 | 334 345 344 357 | 345 | +40 |
| 18 in | 457 | -1 491 -1 492 | 492 | +35 |
| 24 in | 610 | 597 624 598 622 | 610 | 0 |
| 30 in | 762 | 746 776 740 761 | 756 | -6 |

One line fits all five within 1 cm: real = -86.5 mm + 1.126 x reading. It's in
`lucia_tof/zones.py` (`CORRECTION['middle']`) and used for the stop only, and only
where it brings a reading closer; a zone stops the robot if it's in the path as read
or as corrected. With it, the 15 cm stop distance really is 15 cm past the Roomba's
front (before: about 9 cm). The right half of the view read about 2.5 cm farther
than the left at every distance: the sensor may be turned about 10 degrees on the
bracket; not corrected. Expect about +-1.5 cm: the readings shifted that much
after a Pico restart. Left and right sensors: not measured yet (no correction).

Floor, open space (bottom rows, before the update): left 739 770 697 711, middle
618 589 635 635, right 544 528 542 551. Zone status after the update (board at 6 in,
30 s): left 84% status 5, 5% status 9 (now kept), 9% no target; middle 19% / 0% / 82%;
right 77% / 2% / 17%.

## What to send back

A table per sensor, before and after:

| Board at (cm) | Middle four zones, before (mm) | After (mm) |
|---|---|---|
| 15 | | |
| 25 | | |
| 40 | | |
| 60 | | |
| 100 | | |

Also send back:

- the floor (bottom rows), before and after;
- the thin-object reading, before and after;
- frames/s and IMU rate after;
- one or two `zone status` lines;
- anything odd: `NEAR` with nothing there, glitches going up.

What happens with the results:

- **The same error at every distance** (say all 1.5 cm short): a per-sensor
  offset added in `lucia_tof`.
- **An error that grows with distance**: a scale factor.
- **The floor reads differently after the update** (likely: the closest part of
  the floor in a zone is nearer than its strongest part): the new floor values
  go into `lucia_tof/obstacles.py` (`FLOOR_MM`). Otherwise "Low obstacles on
  the map" would see the floor as an obstacle. Until then, leave that setting off.
- **Lots of status 9 in the report**: that's what the update rescued.
- **Lots of statuses other than 5, 9 and 255** (255 = nothing in range): worth a
  closer look.
