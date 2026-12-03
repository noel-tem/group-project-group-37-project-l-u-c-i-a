# L.U.C.I.A. — where everything is

The one-page map of the code. Read this first; follow the links for detail. The
full audit (findings, inventory, plan) is [CODEBASE-AUDIT.md](CODEBASE-AUDIT.md);
the live task list is [TODO.md](TODO.md).

## What it is

An autonomous mapping rover: a Roomba 650 (drive base only, no cleaning) with a
Raspberry Pi 5 on top. Power on, open the control page, **Start mapping →
Explore**: it explores the room by itself (frontier exploration through Nav2),
builds the map and drives back HOME (where mapping started). Next goal: **follow
me** (a person's arm sign makes it follow them; another sign sends it back to
exploring).

## Hardware → software

| Hardware | Connection | Read / driven by |
|---|---|---|
| Roomba 650 (Open Interface, Safe mode) | USB serial `/dev/roomba` | `lucia_control` `roomba_bridge` (only it) |
| RPLidar A2 (30.5 cm up) | USB serial `/dev/rplidar` | `rplidar_ros` (only it) |
| Pico 2: BNO08X IMU + 3× VL53L5CX ToF (25.4 cm up) | USB serial `/dev/imu` | `lucia_tof` `tof_node` (only it) |
| ZED 2 stereo camera | USB 3 (UVC) on the Pi | `src/zed_pi` (own container, starts at boot) |
| Jetson Nano | Ethernet | **legacy**: was the camera computer; see [Legacy](#legacy) |

## What runs on the Pi

```
docker/compose.yml  ──  two containers, both at boot:
  lucia_ros2: colcon build, then web_ui
  web_ui (lucia_web)  ── page + HTTP API on port 8080; Start mapping runs ↓
  ros2 launch lucia_bringup mapping.launch.py
     roomba_bridge   /cmd_vel_safe → wheels; /odom, /battery, ~/reconnect, ~/song
     safety_gate     /cmd_vel → /cmd_vel_safe  (ToF stop, tight-space slowdown)
     tof_node        /imu/data, tof/near, tof/<s>/image|nearest|obstacles|free
     ekf_filter_node /odom + /imu/data → odom→base_link
     rplidar + slam_toolbox   /scan → /map, map→odom
     Nav2 (planner, controller, behaviors, bt_navigator) + mission
  lucia_zed_pi (src/zed_pi): ZED → people, distance, arm signs → UDP JSON to
     web_ui (port 5005) + MJPEG (port 8090), which the page's camera card shows
```

Drive path (every driver goes through the gate): page drive pad / Nav2 /
mission → `/cmd_vel` → `safety_gate` → `/cmd_vel_safe` → `roomba_bridge`
(speed ramp, 0.5 s command timeout) → Roomba.

## Packages and folders

| Where | What | Detail |
|---|---|---|
| [src/ros2/lucia_control](src/ros2/lucia_control) | Roomba driver, wheel math, open-loop odometry, battery, tunes | module docstrings |
| [src/ros2/lucia_bringup](src/ros2/lucia_bringup) | `mapping.launch.py` (the whole stack), EKF config, `safety_gate` | launch docstring |
| [src/ros2/lucia_lidar](src/ros2/lucia_lidar) | lidar + slam_toolbox launch/config, `scan_check` | |
| [src/ros2/lucia_tof](src/ros2/lucia_tof) | sensor Pico reader: ToF + IMU, the stop signal, Nav2 clouds, `tof_check` | [README](src/ros2/lucia_tof/README.md) |
| [src/ros2/lucia_nav](src/ros2/lucia_nav) | Nav2 config, mission node (explore / home / goto), frontiers, stuck check | |
| [src/ros2/lucia_web](src/ros2/lucia_web) | control page (`static/index.html`) + `web_ui` node, settings menu | |
| [src/zed_pi](src/zed_pi) | the ZED on the Pi: MediaPipe pose, stereo distance, arm signs | [README](src/zed_pi/README.md) |
| [src/pico2](src/pico2) | sensor Pico firmware (Noel's, ToF + IMU) | [README](src/pico2/README.md) |
| [src/imu](src/imu), [src/tof_pico](src/tof_pico) | IMU driver / IMU-only stream (Ling's); ToF demos | |
| [src/ros2/lucia_imu](src/ros2/lucia_imu) | optional: IMU-only reader, not launched since 2026-11-10 | |
| [docker](docker) | the ROS 2 image and the boot-time compose file | |

**Configuration**: node defaults are `declare_parameter` calls in each node;
YAML in each package's `config/`; the page's settings menu
([settings.py](src/ros2/lucia_web/lucia_web/settings.py)) overrides them per run
through `mapping.launch.py settings_file:=`. Sensor geometry lives once in
[zones.py](src/ros2/lucia_tof/lucia_tof/zones.py) and
[obstacles.py](src/ros2/lucia_tof/lucia_tof/obstacles.py) (the page imports them).

## Build, test, deploy

- **Tests** (no ROS needed): `cd src/ros2/<package> && python3 -m pytest test` for
  control, imu, tof, web, nav, bringup; `cd src/zed_pi && python3 -m pytest test`.
  ROS behavior is only verified on the robot.
- **Deploy / update / diagnostics on the Pi**: [docs/setup/ros2-pi.md](docs/setup/ros2-pi.md).
  The Pi runs the `dev` branch; `docker compose -f docker/compose.yml restart`
  rebuilds the code.
- **History**: [docs/changelogs](docs/changelogs) (dated), maps in [media/maps](media/maps).

## Ground rules

One program per device. Safe mode always. Every drive command goes through
`safety_gate`. No cleaning features. Keyboard driving is a test tool only.

## Legacy

Kept for reference, not part of the Pi's runtime: the Jetson Nano camera setup
(`docs/jetson-deployment/`, `docs/jetson_nano_zed_setup.md`,
`docs/setup/ros2-jetson.md`, `docs/vision-integration/`, `src/ros2/lucia_vision`,
which the Pi's build skips), and last semester's scripts (`src/scripts/`, the
old control panel). The page shows the ZED on the Pi; internally `JetsonFeed`
(lucia_web) still reads the detection messages, in the format the Jetson used.
