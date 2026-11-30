"""
What the ZED code sends out, in the same form as the Jetson's follow_sender.py
(docs/jetson-deployment/Scripts), so the web page reads either one the same way:

- detections: one UDP JSON message per picture looked at, to the page's
  listener (lucia_web, port 5005):
      {"seq": n, "people": [{"id", "x", "y", "z", "conf"}, ...], "sign": {"id", "kind"} or null}
  x, y, z in meters from the camera (x forward, y left, z up);
- video: an MJPEG stream at /stream.mjpg (or /), which the page relays.

Copied from follow_sender.py (message format, UDP sender, stream handler) so
the ZED code on the Pi doesn't load the Jetson script; test/test_legacy_match.py
checks the messages still match. One change: VideoStream counts who is
watching, so the pictures are drawn and JPEG-encoded only while someone is.

Standard library only (cv2 is passed in by the caller), tested on its own.
"""

import json
import socket
import socketserver
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

JPEG_QUALITY = 70
SEND_PERIOD_S = 0.1             # each viewer gets the newest picture at most this often


def person_record(person_id, position, confidence):
    """One person in a detection message: position (x, y, z) in meters, confidence 0-100."""
    return {
        'id': int(person_id),
        'x': round(position[0], 2),
        'y': round(position[1], 2),
        'z': round(position[2], 2),
        'conf': round(float(confidence), 2),
    }


def message(sequence, people, sign):
    """A detection message: people (person_record), sign ({'id', 'kind'} or None)."""
    return {'seq': int(sequence), 'people': people, 'sign': sign}


class UdpSender:
    """Sends detection messages as compact JSON; a send that fails (no network) is dropped."""

    def __init__(self, host, port):
        self.destination = (host, int(port))
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, msg):
        payload = json.dumps(msg, separators=(',', ':')).encode('utf-8')
        try:
            self.socket.sendto(payload, self.destination)
        except OSError:
            pass

    def close(self):
        self.socket.close()


class _ThreadingHTTPServer(socketserver.ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class VideoStream:
    """
    The newest picture as JPEG, served as MJPEG to every viewer. Ask `watched`
    before drawing a picture: when nobody is watching there's no need to draw
    or encode one. When the last viewer leaves the old picture is dropped, so
    the next one doesn't see a stale picture first.
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._jpeg = None
        self._viewers = 0
        self._stop = threading.Event()
        self._server = None

    @property
    def watched(self):
        with self._lock:
            return self._viewers > 0

    @property
    def viewers(self):
        with self._lock:
            return self._viewers

    def update(self, cv2, picture):
        """Encode a picture (BGR) as the one viewers get next."""
        ok, encoded = cv2.imencode('.jpg', picture, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
        if ok:
            with self._lock:
                self._jpeg = encoded.tobytes()

    def newest(self):
        with self._lock:
            return self._jpeg

    def _viewer(self, change):
        with self._lock:
            self._viewers += change
            if self._viewers == 0:
                self._jpeg = None

    def serve(self, port, host='0.0.0.0'):
        """Start the MJPEG server in the background (all addresses by default, as before). Raises OSError."""
        handler = type('Handler', (_StreamHandler,), {'stream': self})
        self._server = _ThreadingHTTPServer((host, port), handler)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        return self._server

    def stop(self):
        self._stop.set()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._server = None


class _StreamHandler(BaseHTTPRequestHandler):
    stream = None   # set by VideoStream.serve

    def do_GET(self):
        if self.path.split('?', 1)[0] not in ('/', '/stream.mjpg'):
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-cache')
        self.send_header('Connection', 'close')
        self.end_headers()
        stream = self.stream
        stream._viewer(+1)
        try:
            while not stream._stop.is_set():
                jpeg = stream.newest()
                if jpeg is None:
                    time.sleep(0.05)
                    continue
                self.wfile.write(b'--frame\r\n')
                self.wfile.write(b'Content-Type: image/jpeg\r\n')
                self.wfile.write('Content-Length: {}\r\n\r\n'.format(len(jpeg)).encode())
                self.wfile.write(jpeg)
                self.wfile.write(b'\r\n')
                self.wfile.flush()
                time.sleep(SEND_PERIOD_S)
        except OSError:
            pass            # the viewer went away
        finally:
            stream._viewer(-1)

    def log_message(self, format_string, *args):
        pass
