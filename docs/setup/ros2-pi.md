# ROS2 on the Raspberry Pi

How the robot's software runs on the Pi 5, how to use it day to day, and how to
update and debug it. Current as of 2026-10-17. For what changed when, see
`docs/changelogs/`. For the task list, see `TODO.md`.

---

## Running the robot (the normal way)

1. **Turn on the Roomba and the Pi.** At boot the Pi brings up its own WiFi
   hotspot and starts the software container, which serves the control page.
   Give it a minute or so.
2. **Connect your laptop or phone to the WiFi `lucia-control`** (the password is
   kept off GitHub: ask Christian).
3. **Open http://10.42.0.1:8080** in a browser.
4. Press **Start mapping…** (left column). The settings open (see **Settings**
   below); change what you want and press **Start mapping**. Within about 10
   seconds the Lidar, IMU and Wheels lights should turn green and the map should
   appear; the Navigation light follows once Nav2 has started.
5. Press **Explore** (top right). The robot drives itself
   to the edges of what it has mapped (orange dots, "frontiers"), one after
   another, until nothing is left, then drives back **HOME** (the green H:
   where it was when you pressed Start mapping). Explore works on the robot
   (2026-10-17).
   - **HOME** sends it home at any time.
   - **STOP** (top right, or Space / Esc) stops it where it is. On a phone a
     STOP button also floats at the bottom while the robot drives itself.
   - **Top speed** (starts at the speed limit, 30 cm/s unless changed in the
     settings) is how fast it drives in the open, for Explore, HOME and driving
     by hand. It slows down by itself in
     tight spaces, from the lidar: about 21 cm/s nearing a doorway, 13 cm/s in
     a 0.7 m doorway, and down to 10 cm/s with something within 5 cm of its side
     or 20 cm ahead. It never stops on its own account; backing up and turning
     in place aren't slowed. (`safety_gate`; the settings can turn it off or
     change its distances.)
   - Stay with it: it steers around what the lidar sees, not things lower than
     the lidar (until the ToF safety stop is on; see `use_tof` below).
   - **If it gets stuck** (the wheels turn but the robot doesn't move: a cable,
     a ledge, a chair leg under the lidar, or the Roomba stopping itself at a
     cliff), it notices within about 2-3 s from the lidar and IMU, plays a short
     "uh-oh", backs up 15 cm (if nothing is behind it) and tries another
     frontier; going HOME, it tries again. Stuck 3 times in a row with no goal
     reached in between, it stops and plays a falling tune three times: come and
     help. Places it got stuck show as red **!** on the map, and the **Really
     moving?** metric shows what the check sees. (Not yet tried on the robot.)
6. **Save map ▾** (top right of the map): type a name and press **Save**. The map
   appears in the list underneath; click **download** to get the PNG. Saved maps
   live on the Pi in `~/maps/`.
7. Press **Stop mapping** when done.

**The page** (three columns since 2026-11-10). The top bar has the status lights,
the Roomba's **battery**, the last message, **Horn (H) ▾**, **Explore**, **HOME** and
**STOP**. The left column stays put (no scrolling on a laptop screen): the
**Radar** with the drive arrows on its edges, six key **metrics**, and the
**Mapping** controls (Start / Stop mapping, Reconnect Roomba, Top speed, what the
robot is doing). The middle is the **map**, with the logs drawer under it. The
right column: the **Jetson camera**, the **ToF sensors** and **Telemetry**.
**⤢** on the radar, the camera or the ToF card swaps it into the middle (the map
takes its place, small, with its own ⤢ to come back; the choice is remembered in
that browser). On a phone everything stacks: map, radar and controls, then the
right column.

The **radar** shows, forward up: the lidar right now (red under 0.3 m, amber
under 0.6 m), and the ToF sensors: each one's view as a fan (out to 1 m, the way
it faces), something low they see as orange dots, the floor they see as grey
dots, anything higher than the robot or further than 1 m as rings, and the ToF
stop zone as a dashed box (filled red while it stops the robot).

The **map**:
- Mouse wheel zooms, drag pans; **Fit** shows the whole map, **Follow** keeps
  the robot in the middle. `#follow` or `#zoom=3` at the end of the address sets
  the starting view. **Save map ▾** saves the map and lists the saved ones to
  download.
- Drawn on it: the robot at its real size (18 in across), its trail (violet), the
  planned path (dashed), frontiers, HOME, the current goal, and the live lidar
  points.
- **Click to go**, then click the map, to send the robot to one spot.

Metrics: the left column shows heading, speed, distance driven, area mapped,
really moving? and the nearest obstacle (its arrow points the way the radar
shows it). **All metrics ▸** opens the full set in the drawer under the map:
heading (0° = the way it faced at Start mapping, clockwise), speed the
wheels are told, ground speed (from the map), turn rate (IMU gyro), really
moving? (the stuck check: how much of what the wheels were told the lidar and
IMU saw happen), distance
driven, time mapping, distance from HOME, position, area mapped, frontiers,
nearest obstacle, lidar / IMU / odom message rates, the ToF sensors' frame rates,
Pi CPU temperature, CPU and memory, and the battery.

**ZED camera** (right column): what the ZED sees, with each person's skeleton,
id and distance, and the last sign. The ZED is read on the Pi itself
(`src/zed_pi`, the `zed` container, which starts at boot with the rest), and
the page relays its video, so there's no address to type (until 2026-11-29 the
camera was the Jetson's and its address went under ⚙; `web_ui`'s `camera_url`
parameter can still point it at another MJPEG stream). **⏸** pauses the video,
and the page remembers it; paused, the ZED also stops drawing the picture. With
no picture, the panel says why and keeps retrying. Under the picture: what the
ZED detects (how many people, how far, the last sign and when), from its UDP
messages to `web_ui` (port 5005, parameter `vision_port`).

**ToF sensors** (right column): each sensor's 4×4 zones as seen from behind it,
in cm: something in reach colored (red under 30 cm, amber under 60), the floor
grey, nothing / further than 1 m / higher than the robot plain. The badge says
whether the ToF stop sees something in the robot's path (**NEAR**) or not
(**clear**), and the line under it whether the stop and "Low obstacles on the
map" are on.

**Telemetry** (right column): the Roomba's battery (%, voltage, charge, temperature,
charging or not; `roomba_bridge` reads it every 2 s while mapping), graphs of the
battery over 10 minutes and its current, speed and the Pi's temperature, the
lidar / IMU / wheels and ToF message rates, the Jetson's messages per second,
and the Pi's CPU and memory.

**Logs & metrics** (the bar under the map) shows what's happening on the Pi: the
newest message plus warning / error counts. Open it for every ROS node's log
(mission, Nav2, slam_toolbox, roomba_bridge...), with level / node / text
filters, a **Launch output** tab (the raw `ros2 launch` text, where startup
errors show up), the **Metrics** tab, and **Download** to save what's shown as a
text file.

**Settings** (open with Start mapping…): the values that used to be fixed in the
code, each with a line of help and its default. A dot marks one you changed;
**Reset to defaults** fills them all back in. They apply from that start and are
kept for next time (on the Pi in `~/maps/settings.json`). Groups:
- *Driving:* speed limit (what the Top speed slider goes up to; the Roomba tops
  out at 0.50 m/s), speeding up / slowing down, the same for turning
- *Robot:* use the IMU, robot radius (feeds Nav2's planning, Explore, the
  tight-space slowdown and the drawing)
- *Tight spaces:* on/off, slowest speed, and how much room around it / clear
  ahead means full speed or slowest
- *Explore:* go HOME when done, give up on a frontier after, ignore short
  frontiers
- *Stuck check:* on/off, how far to back up, how many in a row before asking
  for help
- *Driving by hand:* how long after the last key press Explore / HOME carry on
  (0 = never)

How it works: `web_ui` checks the values (`lucia_web/settings.py`), writes them
as a ROS 2 parameters file and starts `mapping.launch.py settings_file:=<it>`,
which hands it to every node after its own settings. Started by hand without
`settings_file`, the nodes use their own defaults.

**Horn and tunes** (on the Roomba's own speaker, while mapping runs): **Horn (H)**
in the top bar, or the **H** key, honks. Its **▾** opens the tunes: the built-in
Horn and Charge!, and saved ones (**×** deletes one). **Import from a MIDI file…**
takes the melody of any MIDI file on your laptop or phone: pick the part that
has the tune, set where to start and the octave, **Preview here** (in the
browser), **Play on Roomba**, then name it and **Save**. The Roomba plays one
note at a time, at most 64. Saved tunes live on the Pi in `~/maps/tunes.json`
(not in git). Keep the MIDI files themselves out of the repo: fan MIDIs of game
music are arrangements of copyrighted songs.

**Driving by hand** (test tool): WASD or the arrow keys anywhere on the page
except while typing in a text box, or hold an arrow on the radar's edge; it
stops when you let go. Only while mapping runs (the wheels driver is part of it). Driving by hand
during Explore, HOME or a click-to-go pauses it; 3 s after your last key press it
carries on by itself (Explore from wherever you drove it, keeping what it had
learned; HOME and go-to head for the same spot). The autonomy message counts
down. **STOP** cancels that. (How long: in the settings; 0 = never.)

**Speed changes are gradual**, to spare the Pi, lidar and arm: `roomba_bridge`
takes 0.5 s to reach 15 cm/s and 0.3 s to stop from it (1 s and 0.5 s at
30 cm/s). That covers everything, STOP included. Forward speed and turning
change together, so the robot stays on the curve it was told to follow while it
speeds up or slows down. The rates are in the settings (0.3 / 0.6 m/s² for
driving, 1.5 / 3.0 rad/s² for turning).

### What the lights mean

| Light | Green when | If it stays red or yellow |
|---|---|---|
| Mapping | `mapping.launch.py` is running | Press Start mapping; open Logs → Launch output |
| Lidar | `/scan` arrived in the last second | See "Lidar freezes after Start" under Known issues |
| IMU | `/imu/data` arrived in the last second | Is the sensor Pico plugged in (`ls -la /dev/imu`)? Replug it; or turn off "Use the IMU" in the settings to map without it |
| ToF | All three ToF sensors' frames arriving (yellow: some) | Is the sensor Pico plugged in (`ls -la /dev/imu`)? `ros2 run lucia_tof tof_check` with mapping stopped |
| Wheels | `/odom` arrived in the last second | `roomba_bridge` isn't running: check Logs. For whether the Roomba itself answers, look at the battery: it only updates while the Roomba replies (see "Roomba turned off and on" under Known issues) |
| Navigation | The mission node is running and Nav2 is up (yellow: mapping runs but Nav2 isn't ready yet) | Open Logs, filter Warnings and up, look for `lifecycle_manager` or `controller_server` errors |
| Jetson | The Jetson's detection messages arrived in the last second | Is it on and on the cable (`ping 192.168.1.2` from the Pi)? `follow_sender.service` running on it (`journalctl -u follow_sender.service`)? |
| Connection | The page can reach the Pi | Are you on `lucia-control`? Is the Pi on? |
| Battery | The Roomba's charge: green 30% and up, yellow 15-30%, red under 15%; ⚡ = charging | "Battery -": no reading in the last 6 s (not mapping, or the Roomba isn't answering: Reconnect Roomba) |

Yellow means the topic has gone quiet for 1-5 seconds; red means longer, or never.

---

## What runs where

ROS2 Jazzy runs **inside a Docker container**. The Pi runs Debian 13 (Trixie),
which ROS2 doesn't support: Jazzy's apt packages target Ubuntu 24.04 and need
Ubuntu-only library versions. The official `ros:jazzy-ros-base` arm64 image,
plus our additions (`docker/Dockerfile`), sidesteps that.

| Package (`src/ros2/`) | Node | Owns | Publishes / does |
|---|---|---|---|
| `lucia_control` | `roomba_bridge` | `/dev/roomba` | `/cmd_vel_safe` → wheels (Safe mode, re-entered every second); `/odom` estimated from commanded wheel speeds; `~/reconnect` service (Reconnect Roomba); `~/song` topic (horn and tunes, up to 64 notes) |
| `lucia_lidar` | `rplidar_composition` (from `rplidar_ros`) | `/dev/rplidar` | `/scan` at about 10 Hz |
| `lucia_lidar` | `slam_toolbox` | | `/map`, `map`→`odom` |
| `lucia_tof` | `tof_node` | `/dev/imu` (the sensor Pico: IMU + ToF sensors) | `/imu/data` (heading + turn rate; about 100 Hz from Noel's `src/pico2/main.py`, 50 from Ling's `src/imu/stream_main.py`, whichever is on the Pico); `tof/near` and the ToF images once the sensors are wired. Started when "Use the IMU" or "ToF safety stop" is on. Replaced `lucia_imu`'s `imu_bridge` on 2026-11-10 |
| `lucia_bringup` | `ekf_filter_node` (`robot_localization`) | | Combines `/odom` forward speed with IMU heading → `odom`→`base_link` |
| `lucia_bringup` | `safety_gate` | | `/cmd_vel` → `/cmd_vel_safe` (what `roomba_bridge` listens to); with `use_tof:=true`, blocks forward motion while `tof/near` is true or silent |
| `lucia_nav` | Nav2: `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `lifecycle_manager_navigation` | | Plans a path on `/map` and drives it (`/cmd_vel`, `/plan`); settings in `lucia_nav/config/nav2.yaml` |
| `lucia_nav` | `mission` | | Explore (frontiers) / return home / go to a spot: takes `/mission/command`, sends Nav2 goals, publishes `/mission/state` |
| `lucia_web` | `web_ui` | port 8080 | The control page; starts/stops `mapping.launch.py`, sends `/mission/command`, sets Nav2's `speed_limit`, reads every node's log (`/rosout`), keeps saved tunes in `~/maps/tunes.json` |
| `lucia_vision` | | | Jetson/ZED camera code (legacy). Doesn't build on the Pi (needs CUDA); skipped automatically |
| `src/zed_pi` (not ROS; container `lucia_zed_pi`) | `zed_pi.py` | the ZED (`/dev/videoN`) | People (MediaPipe Pose), their distance (stereo), arm signs → UDP to `web_ui`; MJPEG video on port 8090 for the page. Starts at boot; `src/zed_pi/README.md` |

Rule: **one program per device.** Nothing else opens a device's port while its
node runs. That includes VS Code's MicroPico console for the sensor Pico, and
`imu_bridge`, which is no longer started (it can only read `stream_main.py`).

Launch files:
- `lucia_bringup/launch/mapping.launch.py`: everything (control, safety gate,
  IMU, EKF, lidar, slam_toolbox, Nav2 + mission). Options:
  `use_imu:=false` (wheels-only heading), `use_nav:=false` (mapping only, no
  Nav2), `use_tof:=true` (ToF safety stop on, also in the page's settings:
  forward driving stops while something is within 30 cm of a ToF sensor, or
  while they send nothing).
- `lucia_nav/launch/navigation.launch.py`: Nav2 + the mission node only.
- `lucia_lidar/launch/lidar_and_map.launch.py`: lidar + slam_toolbox only, plus
  the `base_link`→`laser` transform (`laser_yaw` default π: the lidar is mounted
  turned around, which `scan_check` confirmed).

Transform tree: `map` → `odom` (slam_toolbox) → `base_link` (EKF, or
`roomba_bridge` without the IMU) → `laser` and `imu_link` (static).

---

## Updating the code on the Pi

Since 2026-11-29 the Pi has internet while it keeps its hotspot: a USB WiFi
adapter (`wlan1`) stays on Christian's home WiFi (see "Network modes" below).
So just SSH in over the hotspot as usual and:

1. Check the internet: `ping -c 3 github.com`. If it fails, see "Internet
   through the USB adapter" below.
2. On the Pi:
   ```bash
   cd ~/repos/group-project-group-37-project-l-u-c-i-a
   git fetch origin && git checkout dev && git pull && git submodule update --init
   docker compose -f docker/compose.yml restart    # rebuilds the ROS2 code on start
   ```
3. If `docker/compose.yml` changed, use `up -d` instead of `restart`
   (`restart` keeps the container's old settings):
   ```bash
   docker compose -f docker/compose.yml up -d
   ```
4. If `docker/Dockerfile` changed, rebuild the image first (about 7 minutes):
   ```bash
   docker build -t lucia/ros2:latest docker/
   docker compose -f docker/compose.yml up -d --force-recreate
   ```

The Pi keeps only the `dev` and `main` branches. Work happens on personal
branches and is merged into `dev`; the Pi pulls `dev`.

(`update.sh` was removed on 2026-10-17. It joined a `lucia` WiFi that doesn't
exist, worked around NetworkManager to do it, and ran `git clean -fd`, which
deletes untracked files such as saved maps.)

---

## Network modes

| Mode | When | Pi address | Internet |
|---|---|---|---|
| Hotspot `lucia-control` (`pi-ap`) | Always, built-in WiFi `wlan0` | `10.42.0.1` | No |
| Home WiFi (`itian-personal`) | Always, USB WiFi adapter `wlan1` | Router's choice (192.168.10.30 on 2026-11-29): `ip -4 addr show wlan1` | Yes |
| Ethernet | Always: the Jetson link (see below) | `192.168.1.1` (Jetson `192.168.1.2`) | No |

Since 2026-11-29 the Pi has two WiFi radios: the built-in one runs the hotspot,
a USB adapter joins the home WiFi for internet. Each connection is tied to its
radio (`connection.interface-name`: `pi-ap` → `wlan0`, `itian-personal` →
`wlan1`), so the home WiFi can never take the hotspot's radio. The hotspot gives
out no internet route, so the Pi's internet goes through `wlan1`. Other saved
WiFi: `LiveLaughLove` (not tied to a radio).

If the USB adapter is unplugged, the Pi still starts its hotspot; it just has no
internet. On a rare boot Linux could swap the two names (built-in = `wlan1`);
then the hotspot wouldn't appear: unplug the adapter and reboot.

### Getting in

You always reach the Pi over its WiFi, never through the Ethernet port (that's
the Jetson's).

**On the hotspot** (what the Pi starts at every boot): join the WiFi
`lucia-control` (password: ask the team), then
- SSH: `ssh lucia@10.42.0.1`
- the page: http://10.42.0.1:8080
- the Jetson, through the Pi: `ssh -J lucia@10.42.0.1 lucia@192.168.1.2` (a
  laptop on the hotspot can't reach the Jetson's cable directly)

**Internet through the USB adapter** (setup, done 2026-11-29; to redo it or to
use another WiFi, from an SSH session over the hotspot):
```bash
nmcli device                          # wlan0 = hotspot, wlan1 = the adapter
sudo nmcli connection modify pi-ap connection.interface-name wlan0
sudo nmcli connection modify "<WiFi name>" connection.interface-name wlan1
sudo nmcli connection up "<WiFi name>"
ping -c 3 github.com
```
None of this touches `wlan0`, so your session stays up. `nmcli device wifi list
ifname wlan1` shows what the adapter can see (press `q` to leave the list). A new
WiFi: `sudo nmcli device wifi connect "<name>" password "<pw>" ifname wlan1`.

**No USB adapter?** The old way still works, but the hotspot goes away
meanwhile: `sudo nmcli connection up "<WiFi name>" ifname wlan0` (session drops;
join that WiFi, `ssh lucia@lucia.local`), and `sudo reboot` to get the hotspot
back. First remove `connection.interface-name` from that connection if it's set
to `wlan1`.

This can't lock you out: the Pi always has the hotspot to fall back on. Changing
the Ethernet port's settings while you're connected through it can, which is
why that port is only ever changed from an SSH session over the hotspot (see
"The Jetson link").

**Turning it off without a screen:** press the Pi 5's power button, then press it
again (on the desktop version of the OS the first press opens a shutdown menu).
Don't hold it down: that cuts the power. Or `sudo poweroff` over SSH. Either way
the container gets told to stop, so mapping stops and the Roomba is released
cleanly before the Pi powers off. (The two-press behavior is from the Pi docs,
not yet tried on this robot.)

---

## The Jetson link (Ethernet)

Since 2026-11-10 the Pi's Ethernet port goes straight to the Jetson Nano. The Pi
is `192.168.1.1` on it and hands the Jetson `192.168.1.2` by DHCP; the Jetson's
own network settings stay on "automatic". Set up on the Pi:

- `Wired connection 1` (NetworkManager): `ipv4.method manual`,
  `ipv4.addresses 192.168.1.1/24`, `ipv4.never-default yes`.
- `/etc/dnsmasq.conf` (the hotspot's DHCP server) got these lines, and on
  2026-11-29 `bind-interfaces` became `bind-dynamic`. With `bind-interfaces`,
  dnsmasq quit at boot whenever the Jetson was off (`unknown interface eth0`:
  the port gets 192.168.1.1 only with a live cable), so laptops joining
  `lucia-control` got no address. `bind-dynamic` starts anyway and picks eth0
  up when the cable comes alive. The `static`
  range means only the Jetson's MAC gets an address, so the Pi can't hand out
  addresses if its port ever ends up on another network; no gateway or DNS is
  sent, so the Jetson keeps its own internet if it has any:
  ```
  interface=eth0
  dhcp-range=set:jetson,192.168.1.0,static,255.255.255.0,24h
  dhcp-host=48:b0:2d:5b:0e:c3,192.168.1.2,lucia-jetson
  dhcp-option=tag:jetson,3
  dhcp-option=tag:jetson,6
  ```
- On the Jetson, `follow_sender.service` runs `follow_sender.py --host 192.168.1.1
  --port 5005 --stream --stream-port 8080`: detections to the Pi's port 5005,
  the camera at `http://192.168.1.2:8080/stream.mjpg` (on the page: Camera → ⚙ →
  `192.168.1.2:8080`). It keeps retrying every few seconds if the camera isn't
  found (`journalctl -u follow_sender.service` on the Jetson).

Check from the Pi: `cat /var/lib/misc/dnsmasq.leases` lists the Jetson,
`ping 192.168.1.2`, and `curl -s --max-time 2 -o /dev/null -w '%{http_code}\n'
http://192.168.1.2:8080/stream.mjpg` prints 200 once the camera runs. To get into
the Jetson: SSH into the Pi, then `ssh lucia@192.168.1.2`. If the Jetson came up
before the Pi, unplug and replug its cable so it asks for an address again.
Its address lasts 24 h, so a dnsmasq restart doesn't cut it off.

**Laptop joins `lucia-control` but gets no address:** dnsmasq isn't running.
`sudo journalctl -u dnsmasq -b --no-pager | tail` on the Pi shows why. To get in
meanwhile, give the laptop `10.42.0.50/24` by hand and `ssh lucia@10.42.0.1`.

**The camera on the page:** Camera → ⚙ → `192.168.1.2:8080`. The Pi relays it;
a browser on the hotspot can't open `192.168.1.2` itself. Checked 2026-11-10:
`200` and about 10 frames a second over the link.

**Power:** with the adapter on hand (2026-11-10), the Nano switched itself off
a minute or two after the camera and the body-tracking model started (Ethan saw
the same; it needs 5 V 4 A in its DC jack; the Waveshare carrier board has no
J48 jumper). In its **5 W mode** it stays on: on the Jetson,
`sudo nvpmodel -m 1` (`sudo nvpmodel -q` shows the mode; it stays after
restarts). Detection is slower in 5 W mode; with a proper 5 V 4 A supply, go
back to full power with `sudo nvpmodel -m 0`. Tip: unplug the ZED before
booting if it keeps switching off, so there's time to SSH in and change the
mode; the sender picks the camera up within seconds of plugging it back in.

2026-11-29: still on micro-USB power (no 5 V 4 A supply on hand), the stream
came through torn (bands of shifted rows) and `dmesg` showed `soctherm: OC
ALARM` every second, even in 5 W mode with the ZED on a powered USB hub. The
Nano throttles itself and can't read the camera in time. `follow_sender.py
--resolution VGA` (default HD720) didn't help: still `OC ALARM`, USB errors
(`uvcvideo: Non-zero status (-71)`) and no picture at all. Only more power
fixes it. Before unplugging the ZED, `sudo systemctl stop follow_sender.service`
(pulling it while the script runs trips the camera driver until a restart).

**Never change the Ethernet settings while you're SSH'd in through that port**
(2026-11-10: that locked Christian out). Check with `echo $SSH_CONNECTION`: it
should start with `10.42.0.` (the hotspot). To give the port back to a router:
`sudo nmcli connection modify "Wired connection 1" ipv4.method auto ipv4.addresses ""`
and remove the lines above from `/etc/dnsmasq.conf`.

---

## Devices and udev rules

`/etc/udev/rules.d/99-lucia.rules` gives each device a fixed name:

```
# RPLidar (CP210x chip)
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", SYMLINK+="rplidar"

# Roomba 650 (FTDI chip)
SUBSYSTEM=="tty", ATTRS{serial}=="BG03LJ9U", SYMLINK+="roomba"

# Sensor Pico (IMU + ToF sensors) - matched by serial: every MicroPython Pico has this vendor/product ID
SUBSYSTEM=="tty", ATTRS{idVendor}=="2e8a", ATTRS{idProduct}=="0005", ATTRS{serial}=="fd92d5f577b9417b", SYMLINK+="imu"

# Roomba 650: Noel's new cable (FTDI FT232R), added 2026-11-10
SUBSYSTEM=="tty", ATTRS{serial}=="BG046PKO", SYMLINK+="roomba"

# Sensor Pico (IMU + ToF), the Pico on the robot since 2026-11-10
SUBSYSTEM=="tty", ATTRS{idVendor}=="2e8a", ATTRS{idProduct}=="0005", ATTRS{serial}=="72919cfe7798b116", SYMLINK+="imu"
```

The last two lines were added on 2026-11-10, when the robot got Noel's new
Roomba cable (serial `BG046PKO`; Windows shows it as `BG046PKOA`) and Noel's
Pico (serial `72919cfe7798b116`). The old lines stay, so either cable and
either Pico get the right name. The robot has one Pico, for the IMU and the ToF
sensors (decided 2026-11-10); if a different one goes on, add a line with its
serial number. Serial numbers of what's plugged in: `ls -l /dev/serial/by-id/`.

Check: `ls -la /dev/roomba /dev/rplidar /dev/imu`. After editing the rules:
`sudo udevadm control --reload && sudo udevadm trigger`, then wait a second, or
replug the device.

Adding a device, such as the ToF Pico: get its IDs with
`udevadm info -q property -n /dev/ttyACM0 | grep -E 'ID_VENDOR_ID|ID_MODEL_ID|ID_SERIAL_SHORT'`.

Everything goes through a **powered USB hub**. Without the official 5 A supply,
the Pi 5 limits its own USB ports to 600 mA in total (`usb_max_current_enable=0`).

---

## The container

`docker/compose.yml` runs it in the background and restarts it at boot
(`restart: unless-stopped`), together with the ZED's container (`zed`, see
`src/zed_pi/README.md`). On start, it runs `colcon build` and then `web_ui`.
Stopping it (`restart`, `down`, or a Pi shutdown) lets `web_ui` stop mapping
first, so the wheels stop and the Roomba is released; that takes a few seconds.
It shares all of `/dev` with access rules by device type, so it starts even if a
device is unplugged, and sees devices that are plugged in later.

```bash
cd ~/repos/group-project-group-37-project-l-u-c-i-a
docker compose -f docker/compose.yml up -d        # start (and at every boot from then on)
docker compose -f docker/compose.yml logs -f      # watch output (Ctrl+C stops watching only; add zed or lucia for one)
docker compose -f docker/compose.yml restart      # after a git pull
docker compose -f docker/compose.yml up -d        # after a change to compose.yml itself
docker compose -f docker/compose.yml down         # stop, and don't start at boot
docker exec -it lucia_ros2 bash                   # a shell inside, for ROS2 commands
```

Inside a `docker exec` shell, ROS2 and our workspace are already loaded. If a
command says `Package '...' not found`, run `source /ros2_ws/install/setup.bash`.

### Running things by hand (debugging)

Stop mapping on the page first: two copies of a node would fight over the same device.

```bash
docker exec -it lucia_ros2 bash
ros2 launch lucia_bringup mapping.launch.py                 # what Start mapping runs
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.5
ros2 run nav2_map_server map_saver_cli -f /maps/<name> --fmt png
```

Without compose (for example, to test a change in isolation), stop the compose
container first (`docker compose -f docker/compose.yml down`), then:
```bash
docker run -it --rm --network=host --device=/dev/rplidar --device=/dev/roomba --device=/dev/imu \
  -v $(pwd)/src/ros2:/ros2_ws/src -v ~/maps:/maps --name lucia_ros2 lucia/ros2:latest bash
colcon build && source install/setup.bash
```
Paste the `docker run` line on its own and wait for the `root@lucia:/ros2_ws#`
prompt before pasting anything else.

### The image

`docker/Dockerfile`, built on the Pi (needs internet, about 7 minutes):
```bash
docker build -t lucia/ros2:latest docker/
```
It adds `python3-serial`, `rplidar_ros`, `slam_toolbox`, `nav2_bringup` (includes
`map_saver_cli`), `teleop_twist_keyboard` and `robot_localization`. It also sets
`ROS_DOMAIN_ID=42`, and a colcon defaults file (skip `lucia_vision`,
`--symlink-install`) so plain `colcon build` works.

---

## The sensor Pico (IMU + ToF)

One Raspberry Pi Pico 2 carries Ling's BNO08X (I²C address `0x4A`; wiring in
`docs/BNO08X Pico2 Setup.md`) and, once they're wired, Noel's three VL53L5CX
ToF sensors (wiring in `src/pico2/README.md`). It's plugged into the Pi over
USB as `/dev/imu`. `lucia_tof`'s `tof_node` reads it, whichever of these two
programs it runs as its `main.py`:

- Noel's `src/pico2/main.py`: ToF + IMU as binary packets. It keeps going with
  whatever is connected (IMU only, ToF only, or both). How to load it from
  the Pi: `src/pico2/README.md`.
- Ling's `src/imu/stream_main.py` (on the robot until Noel's is loaded): IMU
  only, as text, described below.

`stream_main.py` prints one line per reading, about 50 per second:

```
I,<qw>,<qx>,<qy>,<qz>,<gx>,<gy>,<gz>
```
That's the game rotation vector (gyro + accelerometer, no compass, which the
Roomba's motors would throw off) and the gyro in rad/s. Other lines are logged
as `pico: ...`.

**Quick check, without ROS2** (on the Pi, with mapping stopped; readable text
with `stream_main.py` only, `main.py` sends binary):
```bash
stty -F /dev/imu raw -echo
timeout 1 cat /dev/imu | head -3
```

**Load code onto the Pico from the Pi** (`mpremote` is installed via `pipx`):
```bash
M="mpremote connect /dev/imu"
$M exec "from machine import I2C, Pin; print(I2C(1, scl=Pin(3), sda=Pin(2), freq=100000).scan())"   # [74] = BNO08X found
$M fs ls :
$M fs cp src/imu/stream_main.py :main.py
$M reset
```
The driver files `bno08x.py` and `i2c.py` are already in the Pico's root.
`mpremote` can't interrupt the Pico while it's streaming. If it hangs, press
Ctrl+C and replug the Pico, or use VS Code's MicroPico from a laptop. This Pico
used to hold a ToF `main.py`, which is backed up on the Pi as `~/tof_main_backup.py`.

**Mounting:** flat and fixed to the robot. The robot's IMU is mounted upside
down (chip side down, 2026-11-10): `tof_node` turns its readings over, telling
from gravity with Noel's `main.py` (Logs: "IMU board is upside down: turning its
readings over"), from `imu_upside_down` in `lucia_tof/config/tof.yaml` with
`stream_main.py`. Which way it points doesn't matter: only heading and turn rate
are used, and the EKF treats the starting heading as 0.

---

## Diagnostics

| Tool | What it tells you |
|---|---|
| `ros2 run lucia_lidar scan_check` | Closest lidar reading's distance and angle, once a second. Hand in front of the robot ≈ ±180°, on its left ≈ -90° |
| `ros2 run lucia_tof tof_check` | What each ToF sensor sees for 10 s: live nearest distance and NEAR, frames per second, glitches, 4x4 grids, IMU rate (stop mapping first) |
| `ros2 run lucia_tof tof_node --ros-args -p port:=/dev/imu --log-level tof_node:=debug` | IMU heading, turn rate and readings per second every 2 s, plus the Pico's own messages (stop mapping first: it owns `/dev/imu`) |
| `ros2 topic hz /scan` (or `/imu/data`, `/odom`) | Whether a topic is publishing, and how fast |
| `ros2 node list`, `ros2 topic list --no-daemon` | What's running and visible |
| `ros2 run tf2_ros tf2_echo odom laser` | Whether the transform chain is complete |

**Roomba reply check** (are encoder or battery readings coming back at all?).
Stop mapping first, then inside the container:
```bash
python3 - <<'EOF'
import serial, time
s = serial.Serial('/dev/roomba', 115200, timeout=1)
time.sleep(1); s.write(bytes([128])); time.sleep(0.2)
def ask(pkt):
    s.reset_input_buffer(); s.write(bytes([142, pkt])); return s.read(2)
r = ask(22); print("battery voltage:", len(r), "of 2 bytes", int.from_bytes(r, 'big') if len(r) == 2 else '')
EOF
```
With the old cable (2026-10-16) this got **0 bytes**. With Noel's new cable
(2026-11-10) it gets all of them: 16224 mV, and 2522 of 2697 mAh charged.

---

## Known issues

- **Fixed 2026-11-10: Roomba replies now reach the Pi** (Noel's new cable,
  `BG046PKO`). The battery is read and shown on the page. `/odom` is still
  estimated from commanded wheel speed (the IMU gives heading); the wheel
  encoders can now be read, which is the next improvement. With the old cable
  (`BG03LJ9U`) nothing came back.
- **Lidar freezes after `Start`** (rare, seen once on a first run): the motor
  spins, but there's no `current scan mode` line and no `/scan`, and Ctrl+C is
  ignored. On the page: Stop mapping, then Start mapping. In a terminal: Ctrl+\ and rerun.
- **Roomba turned off and on, or its battery died:** turn it on and press
  **Reconnect Roomba** on the page, then listen for a short beep. Mapping keeps
  running, so the map isn't lost. (A freshly powered-on Roomba ignores the
  Safe-mode heartbeat until it gets Start; Reconnect reopens the serial port,
  wakes it, sends Start and Safe, and beeps.) No beep: press the Roomba's CLEAN
  button once to wake it and try again. From a terminal:
  `ros2 service call /roomba_bridge/reconnect std_srvs/srv/Trigger`.
- **First line from the IMU** shows up in the log as `Pico: 01477,...`. It's half
  a line caught mid-stream, and harmless.
- **`lucia_vision` build error:** shouldn't happen any more with the current
  image (it's skipped automatically). With an older image, use
  `colcon build --packages-skip lucia_vision`.

---

## First-time setup (a fresh Pi)

1. Install Docker and let `lucia` use it without `sudo`, then log out and back in:
   ```bash
   curl -fsSL https://get.docker.com | sh
   sudo usermod -aG docker lucia
   ```
2. Hotspot and DHCP (`pi-ap`, `dnsmasq`): see the "Raspberry Pi Initial Setup"
   section of the README.
3. Clone the repo to `~/repos/group-project-group-37-project-l-u-c-i-a`, check out
   `dev`, and run `git submodule update --init`.
4. udev rules: see "Devices and udev rules" above.
5. `mkdir -p ~/maps`, build the image, then `docker compose -f docker/compose.yml up -d`.
6. `pipx install mpremote` (for loading code onto the Picos).
7. Make sure nothing else starts on the robot's devices at boot. The old
   `lucia.service` (last semester's web panel) is disabled:
   `sudo systemctl disable --now lucia`.
