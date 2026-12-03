#!/usr/bin/env python3
"""
The ZED 2 on the Raspberry Pi instead of the Jetson: a proof of concept.

The Pi has no NVIDIA graphics chip, so the ZED SDK (its depth and body
tracking) can't run on it. This reads the ZED as a plain USB camera instead
(both eyes side by side in one picture) and does the rest on the Pi's CPU:
- people and their pose: MediaPipe Pose (Google, open source), several at once;
- how far away each one is: from the two eyes' pictures (stereo.py);
- the arm signs: Ethan's rule from follow_sender.py, unchanged (one arm up =
  follow, both = stop, held about a second): arm_signs.py;
- out: the same UDP detection messages and MJPEG video stream as
  follow_sender.py, so the web page shows them like the Jetson's (Camera ⚙ →
  127.0.0.1:8090): outputs.py. The video is drawn and encoded only while
  someone is watching it.

Nothing here loads the Jetson's follow_sender.py any more (2026-11-29): the
parts it used are copied into arm_signs.py and outputs.py, and
test/test_legacy_match.py checks they still agree with it.

Runs in its own container next to the robot's: README.md, compose.yml.
"""

import argparse
import glob
import json
import math
import os
import signal
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import arm_signs                # noqa: E402
import outputs                  # noqa: E402
import people                   # noqa: E402

EYE_SIZES = {'HD720': (1280, 720), 'VGA': (672, 376)}      # one eye's picture; the ZED sends both side by side
PICTURE_FILES = ('.png', '.jpg', '.jpeg', '.bmp')           # --device <file>: a side-by-side picture instead of the camera


def log(text):
    print(text, flush=True)


class CameraError(Exception):
    pass


def find_zed(sysfs='/sys/class/video4linux'):
    """The ZED's video device (/dev/videoN) and its name, from the names the kernel gives cameras; None if there's none."""
    found = []
    for name_file in glob.glob(os.path.join(sysfs, 'video*', 'name')):
        folder = os.path.dirname(name_file)
        node = os.path.basename(folder)
        try:
            with open(name_file) as f:
                name = f.read().strip()
        except OSError:
            continue
        try:
            with open(os.path.join(folder, 'index')) as f:
                index = f.read().strip()        # 0 = the picture device; a second one carries metadata
        except OSError:
            index = '0'
        if 'ZED' in name.upper() and index == '0':
            number = int(node[5:]) if node[5:].isdigit() else 1 << 30
            found.append((number, '/dev/' + node, name))
    if not found:
        return None
    _, device, name = min(found)
    return device, name


class StillPicture:
    """A side-by-side picture file standing in for the camera, for trying this without the ZED."""

    def __init__(self, path, fps):
        import cv2
        self.frame = cv2.imread(path)
        if self.frame is None:
            raise CameraError(f"can't read the picture {path}")
        self.period = 1.0 / fps
        self._next = time.monotonic()

    def read(self):
        now = time.monotonic()
        if now < self._next:
            time.sleep(self._next - now)
        self._next = max(now, self._next) + self.period
        return True, self.frame.copy()

    def release(self):
        pass


def open_camera(device, eye_width, eye_height, fps):
    """The camera (or a stand-in file), checked to send side-by-side pictures of the right size."""
    import cv2
    name = device
    if device == 'auto':
        found = find_zed()
        if found is None:
            raise CameraError('no ZED found: is it plugged in? (lsusb | grep -i 2b03 lists it)')
        device, name = found
    if device.lower().endswith(PICTURE_FILES):
        source = StillPicture(device, fps)
        frame = source.frame
        what = f'{device} (a picture standing in for the camera)'
    else:
        target = int(device) if device.isdigit() else device
        v4l2 = isinstance(target, int) or device.startswith('/dev/')
        source = cv2.VideoCapture(target, cv2.CAP_V4L2 if v4l2 else cv2.CAP_ANY)
        if not source.isOpened():
            raise CameraError(f"can't open {device}")
        if v4l2:
            source.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'YUYV'))    # the only format the ZED sends
            source.set(cv2.CAP_PROP_FRAME_WIDTH, 2 * eye_width)
            source.set(cv2.CAP_PROP_FRAME_HEIGHT, eye_height)
            source.set(cv2.CAP_PROP_FPS, fps)
        ok, frame = source.read()
        if not ok or frame is None:
            source.release()
            raise CameraError(f'{device} opened but sends no pictures')
        what = f'{device} ({name}), {frame.shape[1]}x{frame.shape[0]} at {source.get(cv2.CAP_PROP_FPS):.0f} pictures/s'
    if frame.shape[:2] != (eye_height, 2 * eye_width):
        source.release()
        raise CameraError(f'{device} sends {frame.shape[1]}x{frame.shape[0]} pictures, not {2 * eye_width}x{eye_height} '
                          '(is it on a USB 2 port? Use a blue USB 3 port, or try --resolution VGA)')
    return source, what


class Grabber:
    """
    Reads pictures in the background as fast as the camera sends them and keeps
    only the newest, so the people finder always works on a fresh one (no queue
    builds up behind it when it's slower than the camera). Reopens the camera
    if it stops sending.
    """

    def __init__(self, open_source):
        self._open = open_source
        self._cv = threading.Condition()
        self._frame = None
        self.count = 0
        self._stop = False
        self._stopping = threading.Event()      # wakes the camera retries up at once when stopping
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        source = None
        last_error = None
        while not self._stop:
            if source is None:
                try:
                    source, what = self._open()
                except CameraError as exc:
                    if str(exc) != last_error:
                        log(f'Camera: {exc}. Trying again every 3 s.')
                        last_error = str(exc)
                    self._stopping.wait(3.0)
                    continue
                log(f'Camera: {what}')
                last_error = None
            ok, frame = source.read()
            if not ok or frame is None:
                log('Camera: stopped sending pictures; opening it again.')
                source.release()
                source = None
                self._stopping.wait(1.0)
                continue
            with self._cv:
                self._frame = frame
                self.count += 1
                self._cv.notify_all()
        if source is not None:
            source.release()

    def newest(self, seen, timeout):
        """The newest picture and its number, if newer than number seen; else (None, seen)."""
        with self._cv:
            self._cv.wait_for(lambda: self.count != seen or self._stop, timeout)
            if self.count == seen:
                return None, seen
            return self._frame, self.count

    def stop(self):
        with self._cv:
            self._stop = True
            self._cv.notify_all()
        self._stopping.set()
        self._thread.join(timeout=3.0)


def find_position(stereo, geometry, gray_left, gray_right, points, patch_half):
    """
    The person's position (meters: x forward, y left, z up) from the spots
    people.distance_points picks, at their middle distance; None if no spot
    could be measured.
    """
    samples = []
    for u, v in people.distance_points(points):
        found = stereo.measure(geometry, gray_left, gray_right, u, v, patch_half)
        if found is not None:
            samples.append(found)
    if not samples:
        return None
    samples.sort()
    distance, u, v = samples[len(samples) // 2]
    return stereo.position(geometry, u, v, distance)


def _text(cv2, picture, text, corner, size, color, thickness):
    """Text with a dark outline, readable on light and dark backgrounds."""
    cv2.putText(picture, text, corner, cv2.FONT_HERSHEY_SIMPLEX, size, (0, 0, 0), thickness + 2, cv2.LINE_AA)
    cv2.putText(picture, text, corner, cv2.FONT_HERSHEY_SIMPLEX, size, color, thickness, cv2.LINE_AA)


def draw(cv2, left, shown, sign_text, status, width, resized=None):
    """
    The left picture, at most width wide, with each person's skeleton, id and
    distance (like follow_sender.py). resized: the left picture already shrunk
    the same way (the pose model's copy), drawn on instead of shrinking it again
    when it's the right size; it's drawn on, so pass one that isn't needed after.
    """
    scale = min(1.0, width / float(left.shape[1]))
    size = (int(round(left.shape[1] * scale)), int(round(left.shape[0] * scale)))
    if scale < 1.0 and resized is not None and (resized.shape[1], resized.shape[0]) == size:
        picture = resized
    elif scale < 1.0:
        picture = cv2.resize(left, size, interpolation=cv2.INTER_AREA)
    else:
        picture = left.copy()
    for person_id, points, place in shown:
        spots = {i: (int(p[0] * scale), int(p[1] * scale)) for i, p in enumerate(points) if people.is_point(p)}
        for a, b in people.SKELETON_BONES:
            if a in spots and b in spots:
                cv2.line(picture, spots[a], spots[b], (255, 180, 0), 2)
        for spot in spots.values():
            cv2.circle(picture, spot, 3, (0, 255, 255), -1)
        if place is not None:
            label = 'ID {}  {:.2f} m'.format(person_id, math.sqrt(sum(c * c for c in place)))
        else:
            label = 'ID {}  distance unknown'.format(person_id)
        anchor = spots.get(people.NOSE) or spots.get(people.NECK) or (10, 60)
        _text(cv2, picture, label, (anchor[0], max(anchor[1] - 12, 44)), 0.5, (0, 255, 0), 1)
    _text(cv2, picture, 'sign: {}'.format(sign_text), (10, 24), 0.6, (0, 200, 255), 2)
    _text(cv2, picture, status, (10, picture.shape[0] - 10), 0.45, (255, 255, 255), 1)
    return picture


def run(args):
    import cv2
    import mediapipe as mp
    from mediapipe.tasks.python import BaseOptions, vision
    import stereo

    eye_width, eye_height = EYE_SIZES[args.resolution]
    log(f'ZED on the Pi (proof of concept): {args.resolution}, {eye_width}x{eye_height} per eye, '
        f'up to {args.rate:g} pictures/s, up to {args.max_people} people')

    geometry = stereo.nominal_geometry(eye_width, eye_height)
    calibration = stereo.find_calibration(args.calibration)
    if calibration:
        try:
            geometry = stereo.read_calibration(calibration, eye_width, eye_height)
        except ValueError as exc:
            log(f'Calibration: {exc}; using rough values instead.')
    elif args.calibration and args.calibration.lower() != 'none':
        log(f'Calibration: no SN*.conf file in {args.calibration}; using rough values (README.md, step 3).')
    log(f'Distance: {geometry.describe()}')

    if not os.path.isfile(args.model):
        log(f"Pose model not found: {args.model}")
        return 1
    landmarker = vision.PoseLandmarker.create_from_options(vision.PoseLandmarkerOptions(
        base_options=BaseOptions(model_asset_path=args.model),
        running_mode=vision.RunningMode.VIDEO,
        num_poses=args.max_people,
        min_pose_detection_confidence=0.5,
        min_pose_presence_confidence=0.5,
        min_tracking_confidence=0.5))
    log(f'Pose model: {args.model}')

    sender = outputs.UdpSender(args.host, args.port)
    log(f'Detections to {args.host}:{args.port} (UDP JSON, the same as follow_sender.py)')
    stream = None
    if args.stream_port:
        stream = outputs.VideoStream()
        try:
            stream.serve(args.stream_port)
        except OSError as exc:
            log(f"Video: can't use port {args.stream_port} ({exc}); no video.")
            stream = None
        else:
            log(f'Video: http://<this Pi>:{args.stream_port}/stream.mjpg (page: Camera ⚙ → 127.0.0.1:{args.stream_port})')

    signs = arm_signs.SignDetector(clear_margin_pixels=arm_signs.CLEAR_MARGIN_PIXELS * eye_height / 720.0)
    tracker = people.Tracker(max_jump=0.2 * eye_width)
    patch_half = max(5, int(round(eye_width / 100.0)))          # the square matched between the eyes: 27 px at HD720
    pose_width = min(args.pose_width, eye_width)
    pose_size = (pose_width, int(round(eye_height * pose_width / float(eye_width))))
    period = 1.0 / args.rate
    grabber = Grabber(lambda: open_camera(args.device, eye_width, eye_height, args.fps))

    seen = 0
    stamp_ms = 0
    sequence = 0
    repeat_sign, repeat_left = None, 0
    sign_text, sign_until = 'none', 0.0
    status = ''
    tally = {'since': time.monotonic(), 'done': 0, 'pose_ms': 0.0, 'all_ms': 0.0}
    last_seen_count = 0
    last_people = []
    try:
        while True:
            frame, seen = grabber.newest(seen, timeout=1.0)
            now = time.monotonic()
            if frame is not None:
                left, right = frame[:, :eye_width], frame[:, eye_width:]
                small = left if pose_width == eye_width else cv2.resize(left, pose_size, interpolation=cv2.INTER_AREA)
                rgb = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)
                stamp_ms = max(stamp_ms + 1, int(now * 1000))      # MediaPipe wants them always increasing
                pose_start = time.monotonic()
                result = landmarker.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), stamp_ms)
                pose_ms = (time.monotonic() - pose_start) * 1000.0

                found = [(people.to_pose18(marks, eye_width, eye_height), people.confidence(marks))
                         for marks in result.pose_landmarks]
                found = [(points, conf) for points, conf in found
                         if sum(people.is_point(p) for p in points) >= 4]    # not a ghost with almost nothing visible
                ids = tracker.assign([people.center(points) for points, _ in found], now)
                gray_left = gray_right = None
                if found:
                    gray_left = cv2.cvtColor(left, cv2.COLOR_BGR2GRAY)
                    gray_right = cv2.cvtColor(right, cv2.COLOR_BGR2GRAY)
                records, shown, fired = [], [], None
                for person_id, (points, conf) in zip(ids, found):
                    kind = signs.update(person_id, points, now)
                    if kind is not None:
                        fired = {'id': person_id, 'kind': kind}
                    place = find_position(stereo, geometry, gray_left, gray_right, points, patch_half)
                    if place is not None:
                        records.append(outputs.person_record(person_id, place, conf))
                    shown.append((person_id, points, place))
                records.sort(key=lambda r: r['id'])
                last_people = shown

                if fired is not None:
                    repeat_sign, repeat_left = fired, arm_signs.REPEAT_MESSAGES
                    sign_text = '{} ({})'.format(fired['kind'], fired['id'])
                    sign_until = now + arm_signs.COOLDOWN_SECONDS
                    log(f'Sign: {fired["kind"]} from ID {fired["id"]}')
                elif now >= sign_until:
                    sign_text = 'none'
                packet = outputs.message(sequence, records, repeat_sign if repeat_left > 0 else None)
                sender.send(packet)
                if args.print_messages:
                    log(json.dumps(packet, separators=(',', ':')))
                sequence += 1
                if repeat_left > 0:
                    repeat_left -= 1
                    if repeat_left == 0:
                        repeat_sign = None

                if stream is not None and stream.watched:      # nobody watching: no drawing, no JPEG
                    stream.update(cv2, draw(cv2, left, shown, sign_text, status, args.stream_width,
                                            resized=None if small is left else small))

                tally['done'] += 1
                tally['pose_ms'] += pose_ms
                tally['all_ms'] += (time.monotonic() - now) * 1000.0

            if now - tally['since'] >= args.status_every:
                span = now - tally['since']
                done = tally['done']
                camera_rate = (grabber.count - last_seen_count) / span
                last_seen_count = grabber.count
                who = ', '.join('ID {} {}'.format(pid, '{:.2f} m'.format(math.sqrt(sum(c * c for c in place)))
                                                  if place else 'distance unknown')
                                for pid, _, place in last_people) or 'nobody in view'
                if done:
                    status = 'Pi: {:.1f}/s, pose {:.0f} ms'.format(done / span, tally['pose_ms'] / done)
                    watching = '' if stream is None else '; {} watching the video'.format(stream.viewers)
                    log('{:.1f} pictures/s done (camera sends {:.1f}/s), pose {:.0f} ms, each picture {:.0f} ms; {}{}'.format(
                        done / span, camera_rate, tally['pose_ms'] / done, tally['all_ms'] / done, who, watching))
                else:
                    status = 'Pi: no pictures'
                    log('No pictures from the camera in the last {:.0f} s.'.format(span))
                tally.update(since=now, done=0, pose_ms=0.0, all_ms=0.0)

            if frame is not None:
                wait = now + period - time.monotonic()
                if wait > 0:
                    time.sleep(wait)
    finally:
        grabber.stop()
        if stream is not None:
            stream.stop()
        sender.close()
        landmarker.close()


def parse_args(argv):
    parser = argparse.ArgumentParser(description='The ZED 2 on the Raspberry Pi: people, distance, arm signs (proof of concept).')
    parser.add_argument('--device', default='auto',
                        help="the ZED's video device (/dev/videoN), 'auto' to find it, or a side-by-side picture file for testing")
    parser.add_argument('--resolution', choices=sorted(EYE_SIZES), default='HD720',
                        help='picture size per eye (VGA: lighter, shorter range)')
    parser.add_argument('--fps', type=int, default=15, help='pictures per second asked of the camera')
    parser.add_argument('--rate', type=float, default=10.0, help='at most this many pictures per second are looked at')
    parser.add_argument('--max-people', type=int, default=3)
    parser.add_argument('--pose-width', type=int, default=640, help='the picture is shrunk to this width for the pose model')
    parser.add_argument('--model', default='/models/pose_landmarker_lite.task', help="MediaPipe's pose model file")
    parser.add_argument('--calibration', default='/calib',
                        help="the ZED's calibration file SN<serial>.conf, or a folder with it ('none': rough values)")
    parser.add_argument('--host', default='127.0.0.1', help='where the detections go (the web page listens on UDP 5005)')
    parser.add_argument('--port', type=int, default=5005)
    parser.add_argument('--stream-port', type=int, default=8090, help='MJPEG video on this port (0: none)')
    parser.add_argument('--stream-width', type=int, default=640, help='width of the video stream')
    parser.add_argument('--print', dest='print_messages', action='store_true', help='print each message sent')
    parser.add_argument('--status-every', type=float, default=5.0, help='seconds between status lines in the log')
    args = parser.parse_args(argv)
    if args.rate <= 0 or args.max_people < 1 or args.pose_width < 64:
        parser.error('--rate must be above 0, --max-people at least 1, --pose-width at least 64')
    return args


def main(argv=None):
    args = parse_args(sys.argv[1:] if argv is None else argv)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))     # docker stop: clean up (camera, ports) on the way out
    try:
        return run(args) or 0
    except KeyboardInterrupt:
        return 0


if __name__ == '__main__':
    sys.exit(main())
