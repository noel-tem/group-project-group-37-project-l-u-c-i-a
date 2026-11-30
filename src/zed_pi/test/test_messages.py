"""What this sends is what the web page reads from the Jetson; and finding the ZED among the Pi's cameras."""

import json

import follow_sender as ethan
from lucia_web.logic import JetsonFeed

import zed_pi


def packet(people, sign=None):
    return json.dumps(ethan._message(7, people, sign), separators=(',', ':')).encode()


def test_page_reads_a_person():
    feed = JetsonFeed()
    person = ethan._person_record(3, (2.0, -0.5, 0.25), 97.4)
    assert feed.feed(packet([person]), 100.0)
    status = feed.status(100.0)
    assert status['people'] == [{'id': 3, 'dist_m': 2.08, 'conf': 97.4}]
    assert status['sign'] is None


def test_page_reads_a_sign():
    feed = JetsonFeed()
    assert feed.feed(packet([], {'id': 3, 'kind': 'follow'}), 5.0)
    assert feed.status(5.0)['sign'] == {'id': 3, 'kind': 'follow'}


def fake_camera(root, node, name, index):
    folder = root / node
    folder.mkdir()
    (folder / 'name').write_text(name + '\n')
    if index is not None:
        (folder / 'index').write_text(f'{index}\n')


def test_finds_the_zed(tmp_path):
    fake_camera(tmp_path, 'video19', 'pispbe-input', 0)      # the Pi 5's own video devices
    fake_camera(tmp_path, 'video3', 'ZED 2', 1)               # the ZED's metadata node
    fake_camera(tmp_path, 'video2', 'ZED 2', 0)               # the ZED's pictures
    assert zed_pi.find_zed(str(tmp_path)) == ('/dev/video2', 'ZED 2')


def test_finds_the_zed_without_index_files(tmp_path):
    fake_camera(tmp_path, 'video0', 'ZED 2i', None)
    assert zed_pi.find_zed(str(tmp_path)) == ('/dev/video0', 'ZED 2i')


def test_no_zed(tmp_path):
    fake_camera(tmp_path, 'video0', 'USB webcam', 0)
    assert zed_pi.find_zed(str(tmp_path)) is None


def test_arguments():
    args = zed_pi.parse_args([])
    assert (args.device, args.resolution, args.port, args.stream_port) == ('auto', 'HD720', 5005, 8090)
    assert zed_pi.parse_args(['--resolution', 'VGA']).resolution == 'VGA'
