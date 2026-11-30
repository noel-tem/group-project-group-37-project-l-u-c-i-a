# The ZED 2 on the Raspberry Pi (proof of concept)

Branch `zed-on-pi`. A test of whether the Pi can use the ZED camera itself, without
the Jetson. Not part of the robot's startup and doesn't drive the robot: it only
shows what it sees on the web page, like the Jetson does.

**What it does.** The ZED SDK needs an NVIDIA graphics chip, so it can't run on the
Pi. This reads the ZED as a plain USB camera instead and does the rest on the Pi's
processor:

- **People and their pose**: MediaPipe Pose (Google, open source), up to 3 people.
- **How far away each one is**: from the left and right pictures. More accurate with
  the camera's calibration file (step 3).
- **Arm signs**: Ethan's rule from `follow_sender.py`, unchanged (copied into
  `arm_signs.py`). One arm up is `follow`, both arms up is `stop`, held about a second.
- **The page**: gets the same detection messages and video stream as from the
  Jetson (`outputs.py`). The page still labels them "Jetson". The video is drawn and
  encoded only while someone is watching it (the log line says how many).

**Compared with the Jetson**: no ZED SDK body tracking, rougher distances, and it
shares the Pi's processor with mapping (it runs at low priority, so mapping goes first).

Files: `zed_pi.py` (main), `people.py` (pose points, ids), `stereo.py` (distance),
`arm_signs.py` (the sign rule), `outputs.py` (detection messages, video stream),
`Dockerfile` (its own image, next to the robot's; started at boot by `docker/compose.yml`,
service `zed`), `test/`.
Nothing here loads the Jetson's `docs/jetson-deployment/Scripts/follow_sender.py`
(since 2026-11-29); `test/test_legacy_match.py` checks the copied parts still agree
with it.

## Deploying it on the Pi

All on the Pi over SSH, as user `lucia`. No `sudo` needed. Takes about 15 minutes,
most of it the first build.

**0. Before you start**
- The Pi is on its hotspot and the home WiFi through the USB adapter, as usual.
- Free space for the container, about 1 GB: `df -h ~` (2 GB or more free is plenty).
- The ZED comes off the Jetson. Its script then has no camera and stops sending
  on its own; turning the Jetson off is fine too.

**1. Plug the ZED into the Pi.** Use the powered USB 3 hub: hub into one of the Pi's
**blue** (USB 3) ports, the ZED into the hub, the hub's power plugged in. The hub
powers the camera, so the Pi's USB power stays free for the lidar and the others.
If the hub needs a port that's taken, move that device to another port or onto the
hub: the robot's devices are found by serial number, so ports don't matter.
Then check:
```bash
lsusb | grep -i 2b03
lsusb -t | grep -i -B2 uvc
for d in /sys/bus/usb/devices/*; do grep -qs ZED "$d/product" && echo "$(cat $d/product): $(cat $d/serial 2>/dev/null)"; done
```
- The first should list two lines: `ZED 2` and `ZED-2 HID INTERFACE`.
- The second should show the ZED's line with `5000M` (USB 3). `480M` means USB 2:
  use another blue port or the hub.
- The third shows the camera's serial number next to `ZED-2 HID INTERFACE`. It
  should be `25161264`; if it's another number, use that in step 3.

**2. The code** is in the Pi's normal checkout (`~/repos/group-project-group-37-project-l-u-c-i-a`):
`src/zed_pi` is part of the robot's code since 2026-11-29. (Before that it was a
separate `~/zed-on-pi` worktree; if that's still there and its container runs,
`cd ~/zed-on-pi/src/zed_pi && docker compose down`, then
`git -C ~/repos/group-project-group-37-project-l-u-c-i-a worktree remove ~/zed-on-pi`.)

**3. The camera's calibration file.** It makes distances more accurate. This is
Stereolabs' factory calibration for this one camera, the file the ZED SDK downloads:
```bash
mkdir -p ~/zed-calib
curl -fsSL -o ~/zed-calib/SN25161264.conf "https://calib.stereolabs.com/?SN=25161264"
head -3 ~/zed-calib/SN25161264.conf
```
- It should start with a line like `[LEFT_CAM_2K]`.
- If it says `ERROR : Serial number not found !`, delete it
  (`rm ~/zed-calib/SN25161264.conf`) and copy the Jetson's instead. The Jetson has
  to be on, with the cable in:
  `scp lucia@192.168.1.2:/usr/local/zed/settings/SN25161264.conf ~/zed-calib/`
  (`ls /usr/local/zed/settings/` on the Jetson shows the exact name).
- Without the file it still runs, with rougher distances. The log says which
  one it's using.

**4. Build and start it.** It's the `zed` service in `docker/compose.yml`, so it starts
with the robot's container, and again at every boot. The first build takes about
5–10 minutes and downloads about 150 MB (`up -d` builds it only if the image
`lucia/zed-pi` isn't there yet):
```bash
cd ~/repos/group-project-group-37-project-l-u-c-i-a
docker compose -f docker/compose.yml up -d
docker compose -f docker/compose.yml logs -f zed
```
You should see these lines, in this order:
- `Distance: SN25161264.conf: ... straightened`, or `nominal ZED 2 values` without
  the file.
- `Camera: /dev/videoN (ZED 2), 2560x720 at 15 pictures/s`.
- A status line every 5 seconds, for example
  `8.5 pictures/s done (camera sends 15.0/s), pose 70 ms, ...; ID 1 2.10 m`.

Several `INFO:` / `WARNING:` lines from MediaPipe at startup are normal. Press
Ctrl+C to leave the log; it keeps running.

**5. On the page.**
1. The **ZED camera** card (right column) shows it by itself: there's no address to
   type. ⤢ makes the card big.
2. You should see the left camera's picture with a skeleton and `ID n  2.10 m` on
   each person, and the sign at the top left.
3. Under the picture and in the header (**ZED** light), the detections show.
4. Another MJPEG stream instead (the Jetson's, say): `web_ui`'s `camera_url`
   parameter (`http://<address>:8080/stream.mjpg`).

**6. What to try, and send back:**
1. **Speed, idle:** the status line's `pictures/s done` and `pose ... ms`.
2. **Speed while mapping:** the same line while mapping runs (Start mapping on the
   page). Does mapping still run smoothly?
3. **Distance:** stand 1 m, 2 m and 3 m from the camera, measured with a tape
   measure. What does the page say at each?
4. **Signs:** raise one arm straight up above your head for about 2 s. The log
   says `Sign: follow from ID n` and the page shows it. Then both arms: `stop`.
5. **Two people:** do both get their own ID and distance?
6. **Processor load:** `top`, then press `1` for each core. The page's Pi telemetry
   shows it too.

**Stop it** (until the next boot): `docker compose -f docker/compose.yml stop zed`, from
the repo folder. `start zed` brings it back.

**Update after a change:** a `git pull` and `docker compose -f docker/compose.yml restart`
(it reads the checkout, no rebuild). After a change to the `Dockerfile` or
`requirements.txt`: `docker compose -f docker/compose.yml up -d --build zed`.

**Remove it completely:** take the `zed` service out of `docker/compose.yml`, then
```bash
docker compose -f docker/compose.yml up -d --remove-orphans && docker rmi lucia/zed-pi:latest
cd ~/repos/group-project-group-37-project-l-u-c-i-a && git worktree remove ~/zed-on-pi
rm -r ~/zed-calib
```
Then set the page's camera back to `192.168.1.2:8080`.

## If something's off

| What you see | What to do |
|---|---|
| `Camera: no ZED found` | Check `lsusb \| grep -i 2b03`. Replug the ZED. It mustn't be on the Jetson |
| `sends ... pictures, not 2560x720 (is it on a USB 2 port?)` | Blue port or the USB 3 hub. Or try VGA (below) |
| `Calibration: ... isn't a calibration file` | Step 3 again, or copy the Jetson's file |
| `Permission denied` saving the calibration | Docker created the folder first: `sudo chown lucia: ~/zed-calib` |
| No picture on the page | Is it running? `docker ps` should list `lucia_zed_pi`. Then `curl -s --max-time 3 -o /dev/null -w '%{http_code}\n' http://127.0.0.1:8090/stream.mjpg` should print `200` |
| Few pictures/s, or mapping slows down | Try lighter settings (below): `--rate 5`, `--max-people 1`, `--resolution VGA` |
| The ZED drops off, or the lidar stops | USB power: put the ZED on the powered hub |

**Trying other settings** (in the foreground, Ctrl+C stops it), from the repo folder:
```bash
docker compose -f docker/compose.yml stop zed
docker compose -f docker/compose.yml run --rm zed nice -n 10 python3 /repo/src/zed_pi/zed_pi.py --resolution VGA --rate 5
docker compose -f docker/compose.yml start zed       # back to the normal one
```
All the settings: `docker compose -f docker/compose.yml run --rm zed python3 /repo/src/zed_pi/zed_pi.py --help`.
To keep other settings, change the `zed` service's `command` in `docker/compose.yml`, then `up -d`.

## Tests

On a laptop, from this folder: `python3 -m pytest test`. `test_stereo.py` needs
numpy and OpenCV and is skipped without them; `test_legacy_match.py` needs the
Jetson's `follow_sender.py` in the repo and is skipped without it. The tests need
neither the ZED nor MediaPipe.

**On the Pi (2026-11-29):** it built and ran. 10 pictures/s (the `--rate` cap; the
camera sends 15/s), pose about 56 ms, about 63 ms per picture in all, so it could
do about 15/s uncapped. A person at 0.75 m was measured steadily. Still to try:
distances against a tape measure, the signs, two people, the load while mapping.
The person's ID climbed to 75 within minutes (close to the camera, cut off at the
edges?): if signs don't fire reliably, the IDs need to be steadier.

Before that, on a laptop: with a photo standing in for the camera (left and right
eye 32 px apart), the whole script ran on a laptop. It found the person and
measured 1.98 m, as expected. It sent the page's messages and served the video.
That was on a laptop only. The ZED itself, the speed on the Pi and real
distances can only be checked on the Pi.
