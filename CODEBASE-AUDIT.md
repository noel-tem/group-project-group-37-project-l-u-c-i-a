# L.U.C.I.A. codebase audit (2026-11-29)

Audit of the whole repository, done before a larger cleanup, plus the first
small, safe changes, made on branch `refactor`. The short map of the code is
[ARCHITECTURE.md](ARCHITECTURE.md). This file is the long version: what exists,
what runs, what's wrong, and a plan. Nothing here has been tried on the robot
yet. Items marked **HW** need a hardware check, and §24 has the steps.

Basis: every file in the repo was read (Python, launch, YAML, firmware
headers, the page's script, Docker, docs), plus the `zed-on-pi` branch and the
git history where it mattered. Unit tests were run, and nodes were driven with
stub ROS modules (scratchpad, not in the repo). There is no ROS on the laptop,
so ROS behavior itself is unverified.

---

## 1. Executive summary

- **The architecture is already sound.** About 7 700 lines of active Python (six
  ROS packages and `src/zed_pi`, plus the 1 800-line page) have clear owners and
  one program per device. Every drive
  command goes through one gate. Pure logic sits apart from ROS wiring, with
  359 unit tests. There is no dead code in the active path. The cleanup needed
  is mostly at the edges: legacy material sitting next to active code, a few
  hot paths doing needless work, one oversized web module, and documentation
  spread over too many places.
- **Safety: the robot can be driven by anyone on the home WiFi**, since the
  2026-11-29 USB WiFi adapter. The page listens on every network interface and
  has no login, and ROS 2 discovery isn't limited to the Pi (§6, S1). Christian
  has to decide this; nothing was changed.
- **The Jetson costs the Pi almost nothing at runtime.** It is one UDP listener
  thread, which the ZED-on-Pi code reuses. The remaining coupling is naming
  (`JetsonFeed`, "Jetson" on the page) and one real dependency: the active
  ZED code imported the Jetson script. **That dependency is fixed on this branch.**
- **The biggest avoidable runtime work was in `tof_node`.** It published about
  1 000 messages a second. About 540 of them were redundant or unused: the stop
  signal on every frame, and Nav2 clouds while the Nav2 layer was off. **Fixed
  on this branch**, with the stop's behavior unchanged (§7, P1-1/P1-2).
- **Accuracy is limited by known hardware gaps**, not by code bugs:
  - open-loop `/odom` (the encoders are next, in TODO);
  - the lidar's x/y offset on the robot was never measured;
  - variances that were never measured;
  - ZED person ids that churn, which makes the arm signs unreliable (§9, V3).

What was done on `refactor` (each one its own commit, all tests passing):

| Commit | Change | Risk |
|---|---|---|
| merge | `zed-on-pi` merged: the ZED on the Pi is now part of the main line | none: separate container, started by hand |
| ToF | `tof/near` sent on change + 10 Hz heartbeat (was ~190/s); Nav2 clouds only when "Low obstacles on the map" is on | low, touches the stop signal (§6, S7) **HW** |
| web | map encoding for the page: byte table instead of a per-cell loop (16.7 → 0.3 ms per update, laptop) | very low: proven identical |
| zed_pi | no longer imports the Jetson script; video drawn + encoded only while watched | low **HW** |
| comments | six stale docstrings/comments corrected | none: code proven unchanged |
| docs | `ARCHITECTURE.md` (index), this file | none |

---

## 2. Current runtime architecture

### 2.1 Processes on the Pi

| Process | Started by | Threads beyond the executor | Devices / sockets | Files |
|---|---|---|---|---|
| `web_ui` (lucia_web) | `docker/compose.yml` at boot (`exec`, PID 1 is tini) | HTTP server (a thread per request), UDP listener (port 5005), launch-output reader | TCP 8080 (all interfaces), UDP 5005 (all interfaces) | `/maps/settings.json`, `tunes.json`, `camera.json`, saved maps; `/tmp/lucia_settings.yaml` |
| `ros2 launch lucia_bringup mapping.launch.py` | web_ui's **Start mapping** (child process group; stopped with SIGINT → SIGTERM → SIGKILL) | | | |
| ↳ `roomba_bridge` | launch | none | `/dev/roomba` | |
| ↳ `safety_gate` | launch | none | | |
| ↳ `tof_node` (if IMU or ToF stop on) | launch | serial reader | `/dev/imu` | |
| ↳ `static_transform_publisher` ×2 (imu, laser) | launch | | | |
| ↳ `ekf_filter_node` (if IMU on) | launch | | | |
| ↳ `rplidar_composition` | lidar launch | driver | `/dev/rplidar` | |
| ↳ `slam_toolbox` (async, lifecycle) | lidar launch | | | |
| ↳ Nav2: `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `lifecycle_manager_navigation` | nav launch (unless `use_nav:=false`) | | | |
| ↳ `mission` (lucia_nav) | nav launch | none | | |
| `map_saver_cli` | web_ui **Save map** (subprocess, 30 s timeout) | | | `/maps/<name>.png/.yaml` |
| `zed_pi.py` (container `lucia_zed_pi`) | `docker/compose.yml` service `zed` at boot (since 2026-11-29, after this audit; was by hand from `src/zed_pi/compose.yml`), `nice 10` | camera grabber, MJPEG server | `/dev/videoN`, TCP 8090 (all interfaces), UDP out to 127.0.0.1:5005 | `~/zed-calib` (read-only) |

Container networking is `network_mode: host`, with `ROS_DOMAIN_ID=42`. Discovery
range is not set, so ROS 2 traffic can leave the Pi on every interface.

### 2.2 Nodes: inputs, outputs, timers

| Node | Subscribes | Publishes | Services / actions | Timers |
|---|---|---|---|---|
| roomba_bridge | `cmd_vel` (remapped to `/cmd_vel_safe`), `~/song` | `/odom`, TF odom→base_link (only without EKF), `/battery` | `~/reconnect` (Trigger) | drive 10 Hz, Safe-mode heartbeat 1 Hz, battery 0.5 Hz, one-shot song slots |
| safety_gate | `/cmd_vel`, `/scan`, `tof/near` (only with `use_tof`) | `/cmd_vel_safe` | | check 20 Hz (only with `use_tof`) |
| tof_node | serial | `/imu/data` (~88–100 Hz), `tof/<s>/image` + `nearest` (60 Hz each), `tof/near` (change + 10 Hz), `tof/<s>/obstacles`/`free` (60 Hz each, only with `map_obstacles`), `/diagnostics` (1 Hz), `/tf_static` | | heartbeat 10 Hz, diagnostics 1 Hz, IMU check 1 Hz, IMU log 0.5 Hz |
| ekf_filter_node | `/odom` (vx, vy), `/imu/data` (yaw, yaw rate) | TF odom→base_link, `/odometry/filtered` | | 30 Hz |
| rplidar | serial | `/scan` (~11.7 Hz) | | |
| slam_toolbox | `/scan`, TF | `/map` (every 2 s), TF map→odom | | |
| Nav2 | `/map`, `/scan`, `tof/<s>/obstacles|free`, `/odom`, `speed_limit` | `/cmd_vel`, `/plan`, costmaps | `navigate_to_pose` | controller 10 Hz, local costmap 5/2 Hz, global 1/1 Hz, BT replan 1 Hz |
| mission | `/map`, `mission/command`, `/scan`, `/odom`, `/imu/data` (last three with the stuck check) | `mission/state` (2 Hz, JSON), `/cmd_vel` (stop, back-up), `roomba_bridge/song` | client `navigate_to_pose` | replan 0.5 Hz, state 2 Hz, back-up 10 Hz, stuck check 2 Hz |
| web_ui | `/scan`, `/imu/data`, `/odom`, `/map`, `mission/state`, `/plan`, `/cmd_vel_safe`, `/rosout`, `tof/<s>/image`, `tof/near`, `/battery` | `/cmd_vel`, `mission/command`, `speed_limit` (1 Hz), `roomba_bridge/song` | client `roomba_bridge/reconnect` | drive 10 Hz, resume 5 Hz, pose 5 Hz, speed limit 1 Hz, Pi health 0.5 Hz |

### 2.3 Flows

```
Wheels:   page pad / Nav2 controller / mission back-up ──/cmd_vel──► safety_gate
          ──/cmd_vel_safe──► roomba_bridge (ramp, 0.5 s timeout, Safe mode) ──serial──► Roomba
Pose:     roomba_bridge /odom (commanded speed) + tof_node /imu/data ──► EKF ──► odom→base_link
          rplidar /scan ──► slam_toolbox ──► /map + map→odom ──► Nav2, mission, web_ui
Explore:  /map ──► mission (frontiers, flood fill from the robot) ──navigate_to_pose──► Nav2
          stuck check: /odom vs /scan (scan alignment) + IMU heading ──► back up / skip / help tune
ToF:      Pico (60 frames/s per sensor) ──► tof_node: glitch filter, in-path box ──► tof/near ──► safety_gate
                                         └─► obstacle / free clouds ──► Nav2 tof_layer (when on)
                                         └─► images ──► web_ui ──► page radar + ToF card
Vision:   ZED (USB, side by side) ──► zed_pi: newest frame ─► resize ─► MediaPipe Pose ─► tracker
          ─► stereo distance (patch match, rectified around the spot) ─► arm-sign rule
          ──UDP JSON──► web_ui JetsonFeed ──► page;   MJPEG :8090 ──► web_ui relay ──► page
Page:     browser ──HTTP polls (status 1 Hz, scan 5 Hz, ToF 5 Hz, map 0.5 Hz, logs 1 Hz)──► web_ui
```

---

## 3. Target architecture

Pi-centric, as now. The Pi is the only robot computer, and the ZED is read on
the Pi (`src/zed_pi`).

1. **Vision is a source-agnostic feed.** The page and, later, the mission node
   depend on one detection contract, the UDP JSON message. It should be named
   for what it is (`VisionFeed`), not for the Jetson. Any camera program that
   speaks it is a source: `zed_pi` today, the Jetson's `follow_sender.py` as the
   legacy reference.
2. **Follow-me goes through ROS** when it's built (TODO Phase 6). A small
   receiver node turns the vision messages into `/person` and `/gesture` in
   `base_link`. The mission node gains `follow`. Wheels still go only through
   `safety_gate`. Until then, the UDP contract is enough, and it keeps the ZED's
   heavy dependencies (MediaPipe, OpenCV, Python 3.12) out of the ROS image.
3. **Legacy sits apart.** The Jetson material and last semester's scripts move
   under `legacy/` (or stay where they are, clearly labelled) and are never
   built or started on the Pi.

---

## 4. Functionality inventory

Status: **A** active (normal run), **O** optional (a setting or by hand),
**D** diagnostic / dev tool, **L** legacy, **R** reference.

| # | Capability | Implementation | Entry point | In → out | Status | Tests | Hardware |
|---|---|---|---|---|---|---|---|
| 1 | Drive the wheels from `/cmd_vel` | `lucia_control/roomba_bridge.py`, `motion.py` | `roomba_bridge` | Twist → OI drive direct | A | test_motion | Roomba |
| 2 | Speed ramp (accel/decel, curve kept) | `motion.ramp_twist` | roomba_bridge tick | | A | test_motion | |
| 3 | Command timeout stop (0.5 s) | roomba_bridge `_command_is_stale` | | | A | — (node) | |
| 4 | Safe mode + 1 s heartbeat (recovers after pickup) | roomba_bridge `_enter_mode` | | | A | — | |
| 5 | Open-loop odometry + TF | `odometry.py`, roomba_bridge | | → `/odom`, TF | A | test_odometry | |
| 6 | Battery readout | `battery.py`, `RoombaOI.query` | 0.5 Hz timer | → `/battery` | A | test_battery | new cable |
| 7 | Reconnect Roomba (wake BRC on RTS+DTR, Start, mode, beep) | roomba_bridge `_on_reconnect`, `RoombaOI.wake` | `~/reconnect`, page button | | A | test_roomba_oi | |
| 8 | Tunes on the speaker (≤ 64 notes, 4 slots) | `song.py`, roomba_bridge `_on_song` | `~/song` | JSON → OI song/play | A | test_song | |
| 9 | Clean shutdown (stop, reset, close) | roomba_bridge `shutdown`, compose `init` | SIGINT/SIGTERM | | A | — | |
| 10 | Encoder reading | `RoombaOI.read_encoders` | (unused) | | O (next step) | — | |
| 11 | ToF safety stop (forward blocked; turn/back allowed) | `safety_logic.gate/tof_blocked`, safety_gate | `use_tof` | tof/near → cmd_vel_safe | O (page "ToF safety stop") | test_safety_logic | ToF |
| 12 | Tight-space slowdown (lidar room → speed cap) | `safety_logic.clearances/tight_space_cap/limit_forward` | `tight_space` | /scan → cap | A | test_safety_logic | lidar |
| 13 | One-command bringup with settings file | `mapping.launch.py` | launch | | A | — | |
| 14 | EKF wheels + IMU heading | `config/ekf.yaml` | launch | | A (`use_imu`) | — | IMU |
| 15 | Lidar driver config (Standard scan mode required) | `lucia_lidar/config/rplidar.yaml` | lidar launch | | A | — | lidar |
| 16 | SLAM mapping | `slam_toolbox.yaml`, lidar launch | | /scan → /map | A | — | |
| 17 | Closest-reading print | `scan_check.py` | `ros2 run lucia_lidar scan_check` | | D | — | lidar |
| 18 | Sensor Pico packet parser (CRC, resync, text lines) | `lucia_tof/protocol.py` | tof_node | bytes → packets | A | test_protocol | Pico |
| 19 | Pico clock sync for ToF stamps | `protocol.ClockSync` | tof_node | | A | test_protocol | |
| 20 | IMU from packets or Ling's text lines; upside-down fix | `lucia_tof/imu.py`, tof_node | | → `/imu/data` | A | test_imu | IMU |
| 21 | Near filter (0 mm glitch, 3-frame debounce, covered sensor) | `near_filter.py` | tof_node | | A | test_near_filter | |
| 22 | In-path stop box from sensor geometry | `zones.py` | tof_node | | A | test_zones | |
| 23 | Low obstacles → Nav2 (`tof_layer`) | `obstacles.py`, tof_node, nav2.yaml | page "Low obstacles on the map" | → clouds | O | test_obstacles | |
| 24 | ToF images / nearest Range / diagnostics | tof_node | | | A | — | |
| 25 | ToF check (medians, glitch count) | `tof_check.py` | `ros2 run lucia_tof tof_check` (mapping stopped) | | D | test_tof_check | Pico |
| 26 | IMU-only reader (Ling's stream) | `lucia_imu/imu_bridge.py`, `imu_line.py` | `ros2 run lucia_imu imu_bridge` | | O (fallback, not launched) | test_imu_line | IMU Pico |
| 27 | Nav2 (4 servers, RPP, NavFn, spin/backup/wait) | `lucia_nav/config/nav2.yaml`, `navigation.launch.py` | launch | | A | — | |
| 28 | Mission: explore / home / goto / stop / pause / resume | `mission_logic.py`, `commands.py`, `mission.py` | `/mission/command` | → Nav2 goals, `/mission/state` | A | test_mission_logic | |
| 29 | Frontier finding (reachability flood, ranking) | `frontier.py` | mission | /map → frontiers | A | test_frontier | |
| 30 | Stuck check + recovery (back up, skip, help tune) | `motion_check.py`, mission_logic | mission | /scan,/odom,/imu → actions | A (`stuck_check`) | test_motion_check, test_mission_logic | |
| 31 | Control page (map, radar, metrics, logs, keys, drive pad) | `static/index.html`, web_ui | port 8080 | | A | test_logic | |
| 32 | Start/stop mapping, launch output | `mapping_process.py` | page | | A | test_mapping_process | |
| 33 | Settings menu (20+ settings → typed params file) | `settings.py` | page | → params YAML | A | test_settings | |
| 34 | Driving by hand pauses / resumes the mission | `logic.AutoResume`, web_ui | page | | A | test_logic | |
| 35 | Speed slider → Nav2 `speed_limit` | web_ui | | | A | test_logic | |
| 36 | Save map, list/download maps | web_ui `save_map` (`map_saver_cli`) | page | | A | test_logic (names) | |
| 37 | Horn, built-in and saved tunes, MIDI import | `tunes.py`, web_ui | page | | A | test_tunes | |
| 38 | Camera relay (MJPEG through the Pi), fixed to the ZED on the Pi (`camera_url` parameter; the page's typed address went 2026-11-29) | web_ui `_relay_camera`, `logic.camera_url` | page camera card | | A | test_logic | camera |
| 39 | Vision detections on the page (people, distance, sign) | `logic.JetsonFeed`, UDP 5005 | | | A | test_jetson_feed | camera |
| 40 | Pi health, rates, trail, area, battery graphs | `logic` helpers, web_ui `status` | page | | A | test_logic | |
| 41 | ZED on the Pi: capture, pose, stereo distance, signs, UDP + MJPEG | `src/zed_pi/*` | `docker/compose.yml` service `zed` (at boot) | ZED → UDP/MJPEG | A | test_people, test_stereo, test_messages, test_legacy_match | ZED, USB 3 |
| 42 | ZED calibration file use (rectification) | `stereo.read_calibration` | | | O | test_stereo | |
| 43 | Sensor Pico firmware (ToF + IMU, binary protocol v2) | `src/pico2/main.py` | Pico boot | sensors → USB | A | — (CPython fakes, scratch) | Pico |
| 44 | ToF viewers on a PC | `src/pico2/pc_demo.py`, `pc_heatmap.py` | by hand | | D | — | |
| 45 | BNO08X driver, IMU-only stream | `src/imu/bno08x.py`, `i2c.py`, `stream_main.py`, `main.py` | Pico | | O / R | — | |
| 46 | ToF demos (4×4 / 8×8) | `src/tof_pico/demo*.py` | Pico | | R | — | |
| 47 | Jetson: body tracking, signs, UDP + MJPEG | `docs/jetson-deployment/Scripts/follow_sender.py` (+ `.service`) | Jetson systemd | | L | self-test | Jetson |
| 48 | Jetson: plain stream, detect demo, UDP listen tool | `zed_stream.py`, `zed_detect.py`, `udp_listen.py` | by hand | | L / D | — | |
| 49 | Jetson ROS 2 Humble ZED publisher (C++) | `src/ros2/lucia_vision` | — (Pi build skips it) | | L | — | Jetson + CUDA |
| 50 | 195A: SLAM + avoid web panel, drive demos, lidar tools, keyboard/SSH panels | `src/scripts/**` | `lucia.service` (disabled on the Pi) | | L | — | |
| 51 | 195A docs: serial/SSH scripts, teardown, Pi setup | `docs/Roomba *`, `docs/Raspberry Pi Initial Setup.md` | | | R / historical | — | |
| 52 | udev rules (repo copy for the ToF Pico) | `lucia_tof/udev/99-lucia-tof.rules`, `docs/setup/udev-rules.md` | system | | R (the Pi's live file differs, see ros2-pi.md) | — | |

---

## 5. Repository classification

| Path | Class | Note |
|---|---|---|
| `src/ros2/lucia_control`, `lucia_bringup`, `lucia_lidar`, `lucia_tof`, `lucia_nav`, `lucia_web` | ACTIVE | |
| `src/zed_pi` | ACTIVE (optional at runtime) | merged on this branch |
| `src/pico2/main.py` | ACTIVE firmware | the repo version is newer than what's on the Pico (CLAUDE.md) |
| `src/pico2/pc_*.py`, `src/tof_pico/` | SUPPORT / REFERENCE | |
| `src/imu/` | OPTIONAL firmware (IMU-only) + driver | `bno08x.py` is a vendored driver (1 614 lines) |
| `src/ros2/lucia_imu` | OPTIONAL (fallback reader) | superseded in launch by tof_node, 2026-11-10 |
| `src/ros2/lucia_vision` | LEGACY (Jetson) | inside the colcon workspace, kept out by a Dockerfile skip rule |
| `src/scripts/` | LEGACY (195A) | three copies of `roomba_oi.py` exist (here, `local/`, and the active one in lucia_control) |
| `docs/jetson-deployment/`, `docs/jetson_nano_zed_setup.md`, `docs/setup/ros2-jetson.md`, `docs/vision-integration/` | LEGACY / HISTORICAL | Ethan's area |
| `docs/changelogs/`, `SCHEDULE-195.md`, `media/` | HISTORICAL | |
| `docs/setup/ros2-pi.md`, `udev-rules.md`, `docs/BNO08X Pico2 Setup.md` | ACTIVE docs | |
| `docker/` | ACTIVE | |
| `vl53l5cx/` (submodule) | ACTIVE (Pico library) | |
| `tests/.gitkeep`, `src/.gitkeep`, `docs/.gitkeep` | GENERATED placeholder | harmless |
| `LICENSE` | UNKNOWN | **empty file**, and `package.xml` says `TODO` (§6, S6) |

Hygiene: no caches, builds, logs or secrets are tracked. `.gitignore` covers
`__pycache__`, `build/`, `install/`, `log/` and `secrets/`. Old passwords are
still in git history (known; rotate them).

---

## 6. Critical correctness / safety findings

| # | Finding | Severity | Status |
|---|---|---|---|
| S1 | **The robot can be driven from the home WiFi.** `web_ui` binds 0.0.0.0:8080 with no login, and the Pi joined the home WiFi on `wlan1` on 2026-11-29. Anyone on that network can open the page and drive it, start mapping, or play tunes. ROS 2 discovery is unrestricted too (host network, domain 42): any ROS 2 machine on either network could publish `/cmd_vel`. The ZED video (port 8090, all interfaces) is also viewable from there. | P0 (decision) | **Not changed.** Options: bind the page to the hotspot and localhost only (a `http_bind` parameter); set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` in `docker/compose.yml`, since everything ROS runs on the Pi (also cuts DDS multicast over WiFi); bind the ZED stream to 127.0.0.1, since the page relays it anyway. Each needs a decision and an `up -d`. |
| S2 | If the Pi side dies hard (SIGKILL, kernel panic, USB cable pulled) while driving, the Roomba keeps its last drive command. The Open Interface has no watchdog. Safe mode only stops on a cliff or wheel drop. | P1 (hardware limit) | Documented. Mitigated by `init: true` + SIGTERM handling and the ramp. Only hardware can close it: a physical kill switch, or a watchdog on a microcontroller in the serial path. |
| S3 | After Safe mode drops to Passive (cliff or wheel drop), the 1 s heartbeat puts it back in Safe, and it resumes at the ramp's current speed. Known and documented in roomba_bridge. | P1 | Possible now that replies work: read the OI mode (packet 35), and after a drop restart from 0 speed (TODO Phase 1). |
| S4 | `~/reconnect` runs ~5 s of sleeps inside roomba_bridge's only executor thread. During it there is no `/odom`, no heartbeat and no battery. The wheels are stopped first, and the page stops the mission first, so it's not dangerous, but the EKF and Nav2 see a 5 s gap. | P2 | Proposed: a reentrant callback group or a worker thread, keeping the stop-first order. **HW** |
| S5 | A non-serial exception inside `tof_node`'s reader loop (for example a parser bug) ends the reader thread. The stop side then fails safe (stale → near), but `/imu/data` stops. With the EKF fusing only IMU yaw, heading freezes while the robot turns, and the map smears. `check_imu` logs a warning only. | P1 | Proposed: catch everything in the loop, log, reset the parser, reopen. A small, testable change. |
| S6 | `LICENSE` is empty, and every `package.xml` says `TODO`. The repo is public. | P1 (legal, team decision) | Not changed. |
| S7 | Changed on this branch: `tof/near` now goes out on change + 10 Hz. `safety_gate` acts on every change and treats silence over 0.5 s as blocked. Changes are sent from the serial thread without waiting (unchanged), and the heartbeat comes 5× faster than the stale limit. Values are sent under the node's lock, so an older value can't overtake a newer one (before, both threads could publish out of order). | (change review) | Checked with stub ROS: block on the 3rd close frame, clear, stale → near. **HW**: §24. Rollback: revert commit `ToF: send tof/near when it changes…`. |
| S8 | During a stuck back-up, the mission node publishes `/cmd_vel` at 10 Hz from the same executor that runs the frontier search (every 2 s, if the map changed). The search takes 21–76 ms on the laptop for 200²–400² maps, maybe 2–3× that on the Pi. That stays well under roomba_bridge's 0.5 s timeout, but the margin shrinks with map size. | P5 | Watch. If maps get big, give the back-up its own callback group, or speed up `frontier.py` (§10). |

No defects found in: the ramp math, wheel-speed scaling, the gate's rules,
the near filter, the in-path box geometry, the upside-down IMU flip, map/goal
id bookkeeping in mission_logic (stale results ignored), or the settings
typing. They are covered by tests that match their docstrings.

---

## 7. Performance findings

Measured here (laptop, i7-1355U, Python 3.12). The Pi 5 is roughly 2–3× slower
per core in Python. Rates are from the code, at the sensor rates seen on the
robot.

| # | Finding | Evidence | Status |
|---|---|---|---|
| P1-1 | `tof_node` published `tof/near` on every frame (3 × 60) plus 10 Hz = ~190 messages/s, nearly always the same value. Each was a callback in `web_ui`, and in `safety_gate` with the stop on. | code; stub-ROS run: 180 clear frames → 180 messages before, 2 now | **done**; **HW** CPU check |
| P1-2 | Obstacle + free clouds: 6 topics × 60 Hz = 360 messages/s, received and TF-transformed by both costmaps, even with `tof_layer` off (the default) | code (settings set only `enabled`) | **done**: `map_obstacles` follows the setting |
| — | tof_node total before/after with the defaults: ~1 010 → ~470 messages/s (images 180, ranges 180, IMU ~100, near 10, diagnostics 1) | arithmetic from rates | **HW**: `ros2 topic hz` |
| P2-1 | web_ui encoded every `/map` with a per-cell Python loop, twice (encode + area) | 400×400: 16.7 ms → 0.3 ms; 300²: 9.4 → 0.2; 200²: 4.2 → 0.1 | **done** (equivalence test) |
| P2-2 | zed_pi drew the skeleton overlay and JPEG-encoded every processed picture (10/s), watched or not | draw + JPEG 2.0 ms/picture on the laptop (Pi: a few ms more), 1.2 ms reusing the pose resize, 0 unwatched | **done** |
| P3-1 | Frontier search is pure Python over all cells, every map change (≤ 0.5 Hz) | 21.0 / 43.6 / 75.6 ms for 200² / 300² / 400² (laptop) | not needed yet; §10 N2 |
| P3-2 | The ToF images (180/s) are read only by web_ui, and the page polls them at 5 Hz | code | proposed: an `image_rate` parameter (e.g. 15 Hz per sensor) once someone confirms no other consumer (RViz) is wanted. Saves ~135 messages/s **HW** |
| P3-3 | Container start runs `colcon build` every time (symlink install, so it's quick after the first build) | compose | fine; measure `time docker compose restart` on the Pi |
| P3-4 | Page polling: status 1 Hz, scan 5 Hz (204 when unchanged), ToF 5 Hz (always a full reply; the radar needs it), map 0.5 Hz (204 when unchanged), logs 1 Hz, launch log 0.5 Hz, map list 0.1 Hz | `index.html` | reasonable; browsers throttle hidden tabs |
| P3-5 | Nav2 costmaps publish in full (`always_send_full_costmap`): 60×60 local at 2 Hz, global map at 1 Hz | nav2.yaml | small; nothing on the Pi reads them except Nav2 itself |
| — | Test suite: 359 ROS-package tests in ~5.5 s (lucia_nav 3.2 s); zed_pi 19 (+ stereo with OpenCV: 37) in < 0.5 s | runs | baseline |

Not measurable here (**HW**): CPU per node, memory, `/scan` and `/imu/data`
rates under load, ZED fps while mapping. Commands are in §24.

---

## 8. Accuracy findings

| # | Finding | Impact | Proposal |
|---|---|---|---|
| A1 | `/odom` integrates commanded speed (open loop) | drift, no slip detection; known | encoders (TODO Phase 1 Step B, steps written) |
| A2 | roomba_bridge integrates each tick's *new* command over the interval just past (the wheels ran the previous one) | ≤ one tick (0.1 s) of lead during ramps; cancels out over a start/stop; negligible next to A1 | fix with the encoder change (encoders measure the past interval) |
| A3 | Lidar x/y offset on the robot never measured (`laser_tf` is 0, 0; yaw checked) | maps and the tight-space cap are off by the offset; Nav2 footprint centered wrong | measure, set `laser_tf` x/y (TODO Phase 4) **HW** |
| A4 | EKF / odom / IMU variances are guesses | weighting only; heading comes from the IMU anyway | revisit with encoder data |
| A5 | `/imu/data` is stamped at arrival, once per serial read chunk: packets read together share a stamp. The Pico's own sample time is in each packet (`ClockSync` already does this for ToF) | small timing jitter in the EKF | stamp IMU packets through `ClockSync` too (keep arrival time for Ling's text lines) **HW** |
| A6 | ToF floor distances are hand-measured medians (`obstacles.FLOOR_MM`), one per bottom-row zone | ghost obstacles if the bracket moves | re-measure with `tof_check` after any change to the bracket (documented) |
| A7 | ZED distance without the calibration file uses nominal focal length | rougher, worse off-center | the calibration file is on the Pi (`~/zed-calib`); keep it there |
| A8 | ZED person ids churn (75 within minutes on the Pi). The tracker forgets after 1 s and gives every unmatched detection a new id at once | the sign needs ~1 s by the *same* id, so signs fire unreliably; follow-me would lock onto ids that vanish | V3 below **HW** |

No unit or frame mistakes found: m vs mm, rad vs deg, the image row/column
convention, the left/right naming, quaternion yaw, and the OI's right-wheel-first
byte order are all handled and tested.

---

## 9. Vision findings (`src/zed_pi`)

The path, per processed picture (capped at `--rate` 10/s; the camera sends 15/s):

1. Grabber thread: `VideoCapture.read()` (YUYV → BGR, 2560×720) for every
   camera picture; only the newest is kept (no queue).
2. Main loop: slice left/right (views, no copy), resize left to 640 wide, BGR → RGB.
3. MediaPipe Pose lite, VIDEO mode, up to 3 people. ~56 ms on the Pi: **the cost
   that matters**.
4. Landmarks → POSE_18, ghost filter (≥ 4 points), tracker.
5. Only if people were found: full-frame grey for both eyes, then per person up
   to 3 spots: rectify a small patch, match it along the row, sub-pixel peak,
   distance = f·B/d, median of the spots.
6. Arm-sign rule per person id; the message goes out by UDP.
7. Overlay + JPEG only while watched (**this branch**).

| # | Finding | Proposal |
|---|---|---|
| V1 | **Active code imported the legacy Jetson script** (`sys.path` into `docs/`) | **done**: `arm_signs.py`, `outputs.py`; `test_legacy_match.py` checks they agree with the original |
| V2 | Overlay + JPEG at 10/s with nobody watching | **done** (P2-2) |
| V3 | Id churn (A8): forget after 1 s, new id immediately | two steps, each tried on the Pi: (a) `forget_s` 1 → 2–3 s; (b) a new person needs 2–3 pictures in a row before getting an id (tentative tracks). Keep `max_jump` scaled to the picture. Add tests with recorded centers. |
| V4 | The grabber decodes 15 pictures/s and 5 of them are thrown away | small (decode is in OpenCV's C code); `--fps` can't go lower than 15 on the ZED at HD720. Leave it. |
| V5 | Two full-frame grey conversions whenever someone is in view | convert only the rows the patches need, about 5% of the frame. Small win (~1–2 ms); measure first. |
| V6 | The MediaPipe model downloads from a `latest` URL at image build, unpinned | pin a versioned URL and a checksum in `src/zed_pi/Dockerfile`, for reproducible builds |
| V7 | Output contract: UDP JSON to 127.0.0.1:5005 + MJPEG :8090 (all interfaces) | keep the contract; bind MJPEG to localhost if S1 is decided that way |
| V8 | No ROS output, so the mission can't use people yet | the receiver node of TODO Phase 6 (it takes the UDP contract, so `zed_pi` stays out of the ROS image) |
| V9 | The page and web_ui call it "Jetson" (`JetsonFeed`, `jetson_port`, the `jetson` status key, the header light) | rename to `VisionFeed` / "Camera", keeping `JetsonFeed` as an alias and the JSON key for compatibility. P2, cosmetic. |
| V10 | Camera loss: the grabber reopens every 1–3 s; the page relay drops a camera quiet for 5 s and the page retries | fine as is |

Untested on hardware (from the zed_pi README): distance against a tape measure
at 1/2/3 m, the signs, two people, load while mapping.

---

## 10. Navigation / mapping findings

| # | Finding | Proposal |
|---|---|---|
| N1 | Frontier logic is correct and well tested (flood fill reachability, near-wall exclusion, ranking, failed-goal avoidance, early move-on, goal timeout that survives nudged frontiers) | keep |
| N2 | `frontier.py` is pure Python, O(cells) and, for near-walls, O(occupied × disk). Fine to 400×400 (76 ms, laptop) | if maps grow: run `near_walls` and `frontier_cells` on bytes (`translate`/`find`) or with numpy (installed with ROS). Keep the pure version as the test oracle. |
| N3 | Nav2's progress checker watches open-loop odom, so the stuck check (lidar + IMU) does the real job | encoders will make Nav2's own check meaningful |
| N4 | The `tof_layer` block is written out twice (local + global costmap, 90 lines each) | keep for now: test whether Jazzy's parameter parser accepts YAML anchors before deduplicating |
| N5 | Stuck spots aren't given to Nav2, so plans can route through them again | TODO idea: a small "stuck spots" layer |
| N6 | `allow_unknown: false` + mapped-floor frontiers: right for this robot (first-run lesson) | keep |
| N7 | No velocity smoother: roomba_bridge's ramp does it for every driver, and that's documented | keep |

---

## 11. Sensor findings

| Sensor | Path | Findings |
|---|---|---|
| RPLidar | serial → `rplidar_composition` → `/scan` (sensor-data QoS) → slam_toolbox, Nav2, safety_gate, mission, web_ui | `scan_mode: Standard` required; offset unmeasured (A3); each consumer converts the scan itself, which is cheap (12 Hz, ~ms). No change needed. |
| BNO08X | Pico (game rotation vector + gyro + accel, 100 Hz) → binary packets → `tof_node` → `/imu/data` → EKF (yaw, yaw rate), mission (stuck check), web_ui (turn rate) | upside-down flip decided once, from gravity (tested); arrival-time stamps (A5); thread exit risk (S5) |
| VL53L5CX ×3 | Pico (4×4, 60 Hz each) → packets (CRC16) → near filter + in-path box → `tof/near` → safety_gate; → clouds → Nav2; → images → page | geometry in one place (`zones.py`, `obstacles.py`, also imported by web_ui); message rates fixed on this branch; the Pico's own near flag is ignored (documented) |
| Roomba | OI replies (new cable) → battery every 2 s | encoders and OI mode next (A1, S3) |

Duplicates: robot radius 0.23 appears in nav2.yaml (×2), safety_gate,
mission, web_ui and settings.py. This is intentional: each node keeps a working
default when started by hand, and the page's settings override them all from
one place on every run. Floor distances live in `obstacles.FLOOR_MM` only
(tof.yaml can override them).

---

## 12. Web findings (`lucia_web`)

- `web_ui.py` (1 104 lines) mixes five responsibilities: the ROS side
  (subscriptions, publishers, timers, pose), the HTTP routing, the camera relay,
  file-backed stores (tunes, camera address, settings, maps) and mapping process
  control. The pure parts are already split out (`logic`, `settings`, `tunes`,
  `mapping_process`). **Proposed split**, along real boundaries:
  `web_ui.py` (node: ROS I/O and state), `http_api.py` (handler and routes),
  `camera_relay.py`, `stores.py` (tunes, camera, map files). No behavior change.
  Check it with an HTTP smoke test against stub ROS, before and after.
- `static/index.html` (1 779 lines, one file) works and is browser-checked.
  Splitting it into `app.js` + `style.css` would make edits cheaper, but it
  changes how the page is served (two more static routes). P3.
- No login, and it listens on all interfaces (S1).
- The UDP listener is named for the Jetson but is the generic vision input (V9).
- Map, scan and trail endpoints already answer 204/incremental when nothing
  changed. Payloads are small, apart from the map (base64, once per change).

---

## 13. Deployment / Docker findings

- `docker/Dockerfile`: `FROM ros:jazzy-ros-base` (a moving tag) plus unpinned apt
  packages. Rebuilds are not reproducible. Proposed: record the image digest
  that works, in `docs/setup/ros2-pi.md`.
- `colcon` defaults skip `lucia_vision` (the Jetson package lives in the
  workspace). Moving it to `legacy/` would make the skip unnecessary. Leave the
  rule in place until the image is rebuilt.
- Two compose files (robot, ZED) with separate images: the right call, since
  MediaPipe and Python 3.12 stay out of the ROS image. The ZED container mounts
  the checkout read-only, so a pull + restart updates it.
- `/dev` is shared with device-cgroup rules (ttyUSB, ttyACM; video only in the
  ZED container): good isolation for "one program per device".
- `ROS_AUTOMATIC_DISCOVERY_RANGE` unset (S1).

---

## 14. Test infrastructure findings

- Six ROS packages + zed_pi each have pure-Python tests, run per folder. There
  is no root runner and no CI, although the repo is public and free CI would
  run them on every push.
- Node wiring (ROS callbacks, timers, threads) is untested in the repo. The
  stub-ROS harness that caught real bugs lives only in session scratch space and
  gets rebuilt every time. Proposed: `tools/rosstubs.py` + a few wiring tests
  (tof_node near/clouds, safety_gate block/clear, web_ui HTTP smoke), kept apart
  from the unit tests.
- Characterization tests added on this branch: map encoding vs the old loop,
  and arm signs and messages vs the Jetson original.
- Hardware procedures exist in TODO (checkbox lists). §24 adds this branch's.

---

## 15. Documentation findings

- Fixed on this branch: six stale statements in code comments (Roomba replies,
  lidar direction, `/odom`, ToF mounted, TF set up), and lucia_tof's README on
  the `tof/near` rate.
- Overlap: robot state is told in `CLAUDE.md` (outside the repo), `TODO.md`
  ("Right now" + phases, 524 lines), `README.md` and `docs/setup/ros2-pi.md`
  (616 lines). Each fact should have one home:
  - TODO.md: tasks only;
  - changelogs: history;
  - ros2-pi.md: operating the robot;
  - README: for advisors;
  - ARCHITECTURE.md: where things are.
- `TODO.md`'s "Right now" mixes old dates with current state. Proposed: move the
  history paragraphs to the changelogs, and keep the checkbox list.
- Missing: a changelog for 2026-11-29 (WiFi adapter, zed-on-pi, this branch).

## 16. Context / token-efficiency findings

- Before this branch, no file answered "what runs and where is it" in one page.
  `ARCHITECTURE.md` now does, in ~110 lines with links.
- Module docstrings are long but accurate. They are the subsystem docs, and
  they let an agent read one package without the rest. Keep them; trim history
  out of them over time, since that belongs in changelogs.
- The biggest files an agent must load to change the page are `web_ui.py` and
  `index.html` (§12 split).
- Legacy code next to active code (`src/scripts`, `lucia_vision` inside
  `src/ros2`) costs search noise: a grep for `roomba_oi` finds three copies.
  Moving it (§19) fixes that.

## 17. Legacy Jetson findings

| What | Where | Did | Replaced by | Keep as reference because |
|---|---|---|---|---|
| `follow_sender.py` (+ service) | `docs/jetson-deployment/Scripts` | ZED SDK body tracking on the Nano, arm signs, UDP JSON (10 Hz) to the Pi, MJPEG 8080 | `src/zed_pi` (MediaPipe on the Pi) | the original sign rule and message contract; `test_legacy_match.py` reads it |
| `zed_stream.py`, `zed_detect.py`, `udp_listen.py` | same | plain stream, detection demo, UDP debug listener | zed_pi stream; web_ui listener | setup history |
| Setup guides | `docs/jetson_nano_zed_setup.md`, `docs/setup/ros2-jetson.md`, `docs/jetson-deployment/Archive/*` | JetPack, ZED SDK 3.8.2, ROS 2 Humble, network | — | if the Jetson comes back with proper power |
| `lucia_vision` | `src/ros2/lucia_vision` | C++ ROS 2 Humble ZED publisher (images, VIO, objects) | — | Humble ↔ Jazzy didn't fit; the UDP contract won |
| Planning | `docs/vision-integration/*` | architecture options, power constraints | — | decision history |
| Pi-side link | `docs/setup/ros2-pi.md` "The Jetson link", dnsmasq static lease (system config) | Ethernet + DHCP for the Nano | — | the Pi's Ethernet setup stays harmless |

Runtime cost on the Pi today: one UDP listener thread (blocking receive, 1 s
timeout), which zed_pi also uses, so it's the vision input rather than
Jetson-only code. Everything else Jetson-related is not built and not started.
Coupling left: names only (V9).

---

## 18. Proposed architecture

As in §3. Concretely:

```
Sensors / actuators ──► one owner node each (roomba_bridge, rplidar, tof_node, zed_pi)
                       ──► ROS topics (vision: UDP contract now, a ROS receiver later)
Decisions: mission (explore / home / goto / later follow) ──► Nav2 ──► /cmd_vel
Safety:    safety_gate (ToF stop, tight spaces) ──► /cmd_vel_safe ──► roomba_bridge (ramp, timeout)
Operator:  web_ui (ROS I/O node + HTTP API + stores + camera relay) ◄──► page
```

## 19. Proposed file / directory structure

Moves marked † change paths that the Pi or teammates use. Each needs an OK
first (see the change matrix).

```
ARCHITECTURE.md  CODEBASE-AUDIT.md  README.md  TODO.md
docker/                      (unchanged)
src/ros2/lucia_*             (unchanged; lucia_web gains http_api.py, camera_relay.py, stores.py)
src/zed_pi/                  (stays here: its compose mount and the Pi's deploy steps depend on the depth)
src/pico2/ src/imu/ src/tof_pico/   (firmware, unchanged)
tools/                       test_all.sh, rosstubs.py (+ wiring tests)
docs/setup/ docs/changelogs/ (unchanged)
legacy/
  README.md                  what each item was and what replaced it
  jetson/   † docs/jetson-deployment, docs/jetson_nano_zed_setup.md, docs/setup/ros2-jetson.md,
              docs/vision-integration, src/ros2/lucia_vision
  195a/     † src/scripts, docs/Roomba Serial Scripts, docs/Roomba SSH Scripts
```

## 20. Proposed changes (beyond this branch)

In order of the plan (§23), each one small and separately committed:

1. S5: tof_node reader thread survives any exception.
2. S1: the decision. Then a page bind parameter, the DDS localhost range, and
   the ZED stream on localhost.
3. S3: OI-mode readback; restart the ramp from 0 after a Safe-mode drop.
4. V3: steadier person ids (tested on recorded data, tried on the Pi).
5. A5: IMU packet stamps through `ClockSync`.
6. `tools/test_all.sh` + GitHub Actions running every package's tests.
7. `tools/rosstubs.py` + wiring tests.
8. V9: `VisionFeed` rename with compatibility aliases.
9. web_ui split (§12).
10. Legacy moves (§19), after Ethan's and Christian's OK.
11. P3-2 image rate; V5 partial grey; N2 frontier speed, each only if
    measurements on the Pi show a need.
12. V6 pin the MediaPipe model; record the ROS image digest.
13. Docs: move TODO history to changelogs; changelog for 2026-11-29.

## 21. Risk analysis

| Change | Could go wrong | Caught by | Rollback |
|---|---|---|---|
| tof/near on change (done) | a missed change: robot not stopped, or not released | stub run; HW stop test (§24) | revert the commit |
| clouds tied to the setting (done) | tof_layer on but no clouds | HW: `ros2 topic hz` with the setting on | revert, or set `map_obstacles: true` in tof.yaml |
| map encoding (done) | page map wrong | equivalence test; HW look at the page | revert |
| zed_pi modules (done) | signs or messages differ from before | legacy-match test, end-to-end stub run; HW | revert; or run the old file from `zed-on-pi` |
| comment fixes (done) | none | AST/YAML comparison | — |
| S1 binding / DDS range | locked out of the page, or nodes don't see each other | try on the hotspot with a keyboard + SSH ready | revert the compose line, `up -d` |
| reconnect off the executor (S4) | wheel commands racing the reconnect | stub test + HW | revert |
| legacy moves | broken links; `lucia.service` path; Ethan's habits | link check; grep for paths | `git mv` back |

## 22. Verification strategy

- Every change: the unit tests of every package touched, plus all packages
  before a push.
- Behavior-preserving rewrites get a characterization test against the old
  implementation (as done for the map encoding and the arm signs).
- Node changes: drive the node with stub ROS (feed messages, fire timers, count
  publishes) until that harness is in `tools/`.
- Comment-only changes: compare the parsed code.
- Hardware: the steps in §24, and the TODO checklists. Write down what was seen
  in TODO.md.

## 23. Prioritized implementation plan

| Pri | Item | State |
|---|---|---|
| P0 | S1 network exposure | **decision needed** |
| P1 | ToF message rates (P1-1, P1-2) | **done on `refactor`**, HW check |
| P1 | ZED code independent of the Jetson script (V1) | **done on `refactor`**, HW check |
| P1 | S5 tof_node reader robustness | proposed |
| P1 | S3 OI-mode readback / ramp after a drop; encoders (A1) | proposed (TODO Phase 1) |
| P1 | V3 steadier person ids | proposed, HW |
| P1 | S6 license | team decision |
| P2 | web encoding (P2-1), video skip (P2-2) | **done on `refactor`** |
| P2 | web_ui split; VisionFeed rename; S4 reconnect off the executor | proposed |
| P3 | ARCHITECTURE.md, this audit, stale comments | **done on `refactor`** |
| P3 | test runner + CI; stub harness in `tools/`; TODO/changelog tidy | proposed |
| P4 | legacy moves; MediaPipe model pin; image digest | proposed (needs OK) |
| P5 | image rate, partial grey, frontier speed-up, A5 IMU stamps, S8 | only if measurements on the Pi call for it |

---

## Change matrix

Every deletion, move, merge, rename or replacement, done or proposed. Nothing
has been deleted.

| OLD | NEW | Functionality | Status | Verification |
|---|---|---|---|---|
| branch `zed-on-pi` (`src/zed_pi/*`) | merged into `refactor` | ZED on the Pi | preserved | same files; its tests pass |
| `follow_sender.py`: `classify_arm_sign`, `SignDetector`, `SIGN_*` constants, wrist/eye indices (as used by zed_pi) | `src/zed_pi/arm_signs.py` (copy) | arm-sign rule | preserved (copied; original untouched, legacy) | `test_legacy_match.py`: rule over many poses, detector over 400 steps, constants |
| `follow_sender.py`: `_person_record`, `_message`, `UdpSender`, `VideoStreamHandler`, `ThreadingHTTPServer`, `_update_video_frame`, `VIDEO_STOP` (as used by zed_pi) | `src/zed_pi/outputs.py` (`person_record`, `message`, `UdpSender`, `VideoStream`) | detection message, UDP, MJPEG | preserved + improved (viewer count) | legacy-match JSON test; end-to-end stub run with the page's `JetsonFeed` |
| `follow_sender.SKELETON_BONES` (as used by zed_pi) | `people.SKELETON_BONES` | overlay drawing | preserved | legacy-match test (equal) |
| `zed_pi.start_stream()` | `outputs.VideoStream.serve()` | MJPEG server, all interfaces | preserved | end-to-end run (viewer got JPEGs) |
| `zed_pi.draw()` always resizing | `draw(..., resized=)` reusing the pose picture | overlay | preserved (same pixels) | `np.array_equal` in the stub run |
| `logic.encode_grid` / `mapped_area_m2` loop | byte-table path + the same loop as fallback | page map, mapped area | preserved | test against the old rule, every int8 value |
| `tof_node`: `tof/near` on every frame | on change + `near_rate` heartbeat | stop signal | preserved semantics | stub run; HW §24 |
| `tof_node`: clouds always on (`map_obstacles: true`) | follow the page's "Low obstacles on the map" (`false` by default) | Nav2 low obstacles | preserved (published when the only consumer is on) | test_settings; HW |
| six stale comments | corrected | — | docs | AST / YAML comparison |
| *proposed* `src/scripts/**`, `docs/Roomba Serial Scripts`, `docs/Roomba SSH Scripts` | `legacy/195a/` | 195A panel, demos, tools | legacy | `lucia.service` path updated or noted; link check |
| *proposed* Jetson docs + `src/ros2/lucia_vision` | `legacy/jetson/` | Jetson setup and code | legacy | link check; colcon still builds (skip rule harmless) |
| `src/zed_pi/compose.yml` (started by hand) | `docker/compose.yml` service `zed` (at boot) | running the ZED | preserved (start/stop/logs: `docker compose -f docker/compose.yml … zed`) | compose file parses; HW: `docker ps` after `up -d` and after a reboot |
| page camera address (⚙, `/api/camera` POST, `~/maps/camera.json`) | `web_ui` parameter `camera_url`, default the ZED on this Pi | which stream the page shows | superseded at Christian's request ("hard code the ZED") | page script parses; HW: card shows the picture with no setup |
| web_ui parameter `jetson_port` | `vision_port` | detection listener | renamed (nothing set it) | — |
| *proposed* `logic.JetsonFeed` | `VisionFeed` (+ `JetsonFeed` alias), `vision_port` (old name still accepted) | vision input | preserved | existing tests under both names |
| *proposed* `web_ui.py` (one module) | `web_ui.py` + `http_api.py` + `camera_relay.py` + `stores.py` | page backend | preserved | HTTP smoke test before/after |

---

## 24. Trying this branch on the robot

The branch has everything `dev` has, plus the commits above. The Pi keeps only
`dev` and `main`, so check it out **detached** (no new local branch):

```bash
# On the Pi, over the hotspot (internet through wlan1)
cd ~/repos/group-project-group-37-project-l-u-c-i-a
git fetch origin
git checkout --detach origin/refactor
git submodule update --init
docker compose -f docker/compose.yml restart        # rebuilds the code (no compose.yml change)
```

Back to normal afterwards: `git checkout dev && docker compose -f docker/compose.yml restart`.

**1. ToF signal rate** (Start mapping with the defaults; then, in the container:
`docker exec -it lucia_ros2 bash`, already sourced):

```bash
ros2 topic hz /tof/near            # expect about 10 (was about 190)
ros2 topic hz /tof/middle/obstacles   # expect nothing (setting off)
ros2 topic echo /tof/near          # hand in front of the middle sensor: true, then false when removed
```

**2. ToF stop** (Stop mapping, Start mapping with "ToF safety stop" on): drive
forward toward a box with the pad. It must stop about 15 cm before it, and
turning and backing up must still work. Driving along a wall must not stop it.
Logs show "Safety stop…" and "Safety stop cleared".

**3. Low obstacles** (Start mapping with "Low obstacles on the map" on):
`ros2 topic hz /tof/middle/obstacles` gives about 60. Nav2 logs show no costmap
errors.

**4. CPU before/after.** Same conditions (mapping running, robot still, page
open), once on `dev` and once on `refactor`:

```bash
top -b -c -d 5 -n 3 -o %CPU | grep -E "tof_node|safety_gate|web_ui|mission|ekf|slam|controller_server" | head -20
```

Compare the `tof_node`, `safety_gate` and `web_ui` lines (`-c` shows each
process's command line, so the node name is visible).

**5. The page's map** draws as before while driving, and "Area mapped" is sensible.

**6. ZED on the Pi** (a service of `docker/compose.yml` since 2026-11-29, so it starts
with the rest; the old `~/zed-on-pi` container has to go first, since it has the
same name):

```bash
cd ~/zed-on-pi/src/zed_pi && docker compose down        # the old by-hand container, if it's there
cd ~/repos/group-project-group-37-project-l-u-c-i-a
docker compose -f docker/compose.yml up -d               # starts the ZED's container (and at every boot)
docker compose -f docker/compose.yml logs -f zed
```

With the page's camera card closed, the 5 s log line ends "0 watching the
video". Open the card: "1 watching", and the picture shows. Compare
`docker stats --no-stream lucia_zed_pi` with the card closed and open. Raise one
arm for a second: the log shows "Sign: follow from ID n".

Write the results in TODO.md (or tell Claude), including anything that behaved
differently from `dev`.
