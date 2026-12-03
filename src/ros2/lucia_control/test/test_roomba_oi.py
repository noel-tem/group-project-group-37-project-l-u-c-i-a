"""Tests for roomba_oi.py's byte encoding, with a fake serial port. Run from src/ros2/lucia_control:  python3 -m pytest test"""

import pytest

serial = pytest.importorskip('serial')      # roomba_oi imports pyserial

from lucia_control.roomba_oi import RoombaOI  # noqa: E402


class FakeSerial:
    def __init__(self):
        self.written = []

    def write(self, data):
        self.written.append(list(data))


def make_roomba():
    roomba = RoombaOI.__new__(RoombaOI)     # skip __init__: no real port
    roomba.ser = FakeSerial()
    return roomba


def test_beep_defines_and_plays_a_song():
    roomba = make_roomba()
    roomba.beep()
    assert roomba.ser.written == [[140, 3, 2, 72, 8, 79, 12], [141, 3]]


def test_start_and_safe_opcodes(monkeypatch):
    monkeypatch.setattr('time.sleep', lambda s: None)
    roomba = make_roomba()
    roomba.start()
    roomba.safe_mode()
    assert roomba.ser.written == [[128], [131]]


def test_define_and_play_song():
    roomba = make_roomba()
    roomba.define_song(1, [(60, 16), (0, 8)])
    roomba.play_song(1)
    assert roomba.ser.written == [[140, 1, 2, 60, 16, 0, 8], [141, 1]]


@pytest.mark.parametrize('slot, notes', [(4, [(60, 8)]), (0, []), (0, [(60, 8)] * 17)])
def test_define_song_rejects(slot, notes):
    with pytest.raises(ValueError):
        make_roomba().define_song(slot, notes)


class LineRecorder:
    """Fake serial port that records RTS/DTR changes, to check the wake pulse."""

    def __init__(self):
        self.changes = []

    def __setattr__(self, name, value):
        if name in ('rts', 'dtr'):
            self.changes.append((name, value))
        object.__setattr__(self, name, value)


def test_wake_pulses_rts_and_dtr_together(monkeypatch):
    # RTS reaches BRC on the new cable, DTR on the old one: one low pulse on both, then released
    sleeps = []
    monkeypatch.setattr('time.sleep', sleeps.append)
    roomba = RoombaOI.__new__(RoombaOI)
    roomba.ser = LineRecorder()
    roomba.wake()
    states = roomba.ser.changes
    assert [v for n, v in states if n == 'rts'] == [False, True, False]
    assert [v for n, v in states if n == 'dtr'] == [False, True, False]
    assert roomba.ser.rts is False and roomba.ser.dtr is False
    assert sleeps[:2] == [0.5, 0.5]


class FakeRoombaPort:
    """A serial port with a Roomba on the other end, listening at roomba_baud.
    Bytes sent at another speed arrive as garbage, so it doesn't answer them."""

    def __init__(self, roomba_baud, asleep=False):
        self.roomba_baud = roomba_baud
        self.asleep = asleep
        self.baudrate = 115200
        self.timeout = 2
        self.rts = self.dtr = False
        self.pending = b''
        self.sent = []

    def write(self, data):
        data = bytes(data)
        self.sent.append((self.baudrate, list(data)))
        if self.baudrate != self.roomba_baud or self.asleep:
            return
        if data[:1] == bytes([129]):                    # Baud
            self.roomba_baud = {7: 19200, 11: 115200}[data[1]]
        elif data == bytes([142, 22]):                  # battery voltage
            self.pending = (16308).to_bytes(2, 'big')

    def read(self, n):
        out, self.pending = self.pending[:n], self.pending[n:]
        return out

    def reset_input_buffer(self):
        self.pending = b''

    @property
    def wake_pulsed(self):
        return False


def open_with(monkeypatch, port):
    import lucia_control.roomba_oi as oi
    monkeypatch.setattr(oi.time, 'sleep', lambda s: None)
    monkeypatch.setattr(oi.serial, 'Serial', lambda *a, **k: port)
    logs = []
    roomba = oi.open_roomba('/dev/roomba', logs.append)
    return roomba, logs


def test_open_roomba_at_115200_does_nothing_more(monkeypatch):
    port = FakeRoombaPort(115200)
    roomba, logs = open_with(monkeypatch, port)
    assert port.baudrate == 115200 and logs == []
    assert all(b == 115200 for b, _ in port.sent)


def test_open_roomba_switches_it_back_from_19200(monkeypatch):
    port = FakeRoombaPort(19200)
    roomba, logs = open_with(monkeypatch, port)
    assert port.roomba_baud == 115200 and port.baudrate == 115200   # both back at 115200
    assert (19200, [129, 11]) in port.sent
    assert roomba.answers()
    assert 'switching it back to 115200' in logs[0]


def test_open_roomba_that_does_not_answer_stays_at_115200(monkeypatch):
    port = FakeRoombaPort(115200, asleep=True)
    roomba, logs = open_with(monkeypatch, port)
    assert port.baudrate == 115200
    assert not any(d[:1] == [129] for _, d in port.sent)            # never told to change speed
    assert 'not answering' in logs[0]
