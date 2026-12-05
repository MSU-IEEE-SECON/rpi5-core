"""Dashboard: scan conversion, action whitelist, HTTP endpoints (no ROS needed)."""
import json
import math
import os
import tempfile
import time
import urllib.request

import pytest

from rover_bringup import rover_dashboard as D


def test_rover_points_yaw_and_mirror():
    # one return straight ahead of the LiDAR's raw 0 deg, LiDAR mounted backwards
    pts = D.rover_points(0.0, math.radians(1), [1.0], yaw=math.pi, mirror=False)
    assert pts[0][0] == pytest.approx(-1.0) and abs(pts[0][1]) < 1e-9
    # raw +90 deg, mirrored, yaw 180 -> rover angle 180 - 90 = +90 (left)
    pts = D.rover_points(math.radians(90), 0.01, [0.5], yaw=math.pi, mirror=True)
    assert pts[0][0] == pytest.approx(0.0, abs=1e-9) and pts[0][1] == pytest.approx(0.5)


def test_rover_points_mask_and_range():
    ranges = [0.05, 0.15, 0.5, float('inf'), float('nan')]
    pts = D.rover_points(0.0, math.radians(1), ranges, 0.0, False, 1.0, {1: 0.16})
    assert len(pts) == 1 and pts[0][0] == pytest.approx(0.5 * math.cos(math.radians(2)))


@pytest.fixture
def server(monkeypatch):
    root = tempfile.mkdtemp()
    os.makedirs(os.path.join(root, 'pi_setup'))
    with open(os.path.join(root, 'pi_setup', 'rover.sh'), 'w') as f:
        f.write('echo "ran $1"\n')
    monkeypatch.setattr(D, 'ROOT', root)
    m = D.Model()
    srv = D.serve(m, 0)
    yield m, f'http://127.0.0.1:{srv.server_address[1]}'
    srv.shutdown()


def _post(url, name):
    req = urllib.request.Request(url + '/api/action', json.dumps({'name': name}).encode(),
                                 {'Content-Type': 'application/json'})
    try:
        return json.load(urllib.request.urlopen(req))
    except urllib.error.HTTPError as e:
        return json.load(e)


def test_http_and_actions(server):
    m, url = server
    assert b'Rover' in urllib.request.urlopen(url + '/').read()
    m.on_scan(0.0, math.radians(1), [1.0] * 360)
    sc = json.load(urllib.request.urlopen(url + '/api/scan'))
    assert len(sc['pts']) > 100 and sc['age_s'] < 1.0
    assert len(json.load(urllib.request.urlopen(url + '/api/arena'))['walls']) == len(D.A.WALLS)
    assert _post(url, 'rm -rf')['ok'] is False          # only known commands
    assert _post(url, 'snapshot')['ok'] is True
    for _ in range(50):
        st = json.load(urllib.request.urlopen(url + '/api/status'))
        if st['action']['rc'] is not None:
            break
        time.sleep(0.05)
    assert st['action']['rc'] == 0 and st['action_out'] == ['ran snapshot']


def test_estop_calls_ros_side_then_stops(server):
    m, url = server
    hit = []
    m.estop_cb = lambda: hit.append(1)
    r = _post(url, 'estop')
    assert r['ok'] and hit == [1] and m.action['name'] == 'stop'


def test_set_mirror_writes_calib(server, monkeypatch, tmp_path):
    m, url = server
    from rover_bringup import lidar_calib
    path = str(tmp_path / 'lidar_calib.json')
    monkeypatch.setattr(lidar_calib, 'DEFAULT_PATH', path)
    monkeypatch.setattr(lidar_calib.save, '__defaults__', (path,))
    monkeypatch.setattr(lidar_calib.load, '__defaults__', (path,))
    req = urllib.request.Request(url + '/api/calib', json.dumps({'laser_mirror': False}).encode())
    assert json.load(urllib.request.urlopen(req))['ok']
    assert json.load(open(path))['laser_mirror'] is False and m.mirror is False


def _bundle(entries):
    import io
    import tarfile
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w:gz') as tf:
        for name, data in entries:
            info = tarfile.TarInfo(name)
            info.size = len(data)
            tf.addfile(info, io.BytesIO(data))
    return buf.getvalue()


def test_install_bundle_installs_and_backs_up(tmp_path):
    root, keep = tmp_path / 'root', tmp_path / 'keep'
    (root / 'pi_setup').mkdir(parents=True)
    (root / 'pi_setup' / 'rover.sh').write_text('old')
    ok, msg, files = D.install_bundle(_bundle([('pi_setup/rover.sh', b'new'),
                                               ('ros2_ws/src/x/a.py', b'print(1)'),
                                               ('VERSION', b'v1\n')]), str(root), str(keep))
    assert ok, msg
    assert (root / 'pi_setup' / 'rover.sh').read_text() == 'new'
    assert (root / 'ros2_ws' / 'src' / 'x' / 'a.py').exists()
    assert D.deployed_version(str(root)) == 'v1'
    assert any(p.name.startswith('backup_') for p in keep.iterdir())


def test_install_bundle_refuses_bad_paths(tmp_path):
    for bad in ('../evil.sh', '/etc/passwd', 'home/rover/.bashrc'):
        ok, msg, _ = D.install_bundle(_bundle([(bad, b'x')]), str(tmp_path), str(tmp_path / 'k'))
        assert not ok and 'refusing' in msg
    ok, msg, _ = D.install_bundle(b'not a tarball', str(tmp_path), str(tmp_path / 'k'))
    assert not ok


def test_dpad_left_and_cross_presses_are_seen_once_per_press():
    import io
    import struct
    from rover_bringup.rover_dashboard import pad_presses
    ev = lambda v, kind=0x02, n=6: struct.pack('IhBB', 0, v, kind, n)  # noqa: E731
    stream = (ev(-32767, 0x82)              # initial state: held at start, not a press
              + ev(1, 0x81, 0)                    # Cross held at start: not a press
              + ev(0) + ev(-32767) + ev(-32767)   # one press (repeat event ignored)
              + ev(32767) + ev(0)                 # right: not a press
              + ev(-32767, n=0)                   # left stick X: not the D-pad
              + ev(1, 0x01, 0) + ev(0, 0x01, 0)   # Cross press + release
              + ev(1, 0x01, 1)                    # Circle: not Cross
              + ev(-32767) + ev(0))               # second D-pad press
    assert list(pad_presses(io.BytesIO(stream))) == ['dpad_left', 'cross', 'dpad_left']


def test_p1_counts_from_the_first_sighting_inside_24_in(tmp_path, monkeypatch):
    import rover_bringup.rover_dashboard as RD
    m = RD.Model()
    m.trials = RD.D.TrialLog(str(tmp_path / 't.json'))
    car = lambda d: [(d, y) for y in (-0.02, 0.0, 0.02)]  # noqa: E731
    m.demo_op({'op': 'detect_start', 'board': False})
    for _ in range(20):
        m._count_car(car(0.70), m.det)                    # 27.6 in: not yet a scan of the trial
    for d in (0.60, 0.50, 0.40, 0.30, 0.20, 0.10, 0.06):  # seen all the way in, down to 2.4 in
        m._count_car(car(d), m.det)
    ok, res = m.demo_op({'op': 'detect_stop'})
    assert ok and res['ok'] and res['scans'] == 7 and res['before'] == 20
    m.demo_op({'op': 'detect_start', 'board': False})
    for d in (0.70, 0.40, 0.30):                          # first seen at 15.7 in: fails
        m._count_car(car(d), m.det)
    ok, res = m.demo_op({'op': 'detect_stop'})
    assert ok and not res['ok']


def test_flag_dpad_up_down_and_raise_once_at_lap_3():
    import io
    import struct
    from rover_bringup.flag_servo import FlagServo, UP_US, DOWN_US
    ev = lambda v, n=7: struct.pack('IhBB', 0, v, 0x02, n)  # noqa: E731
    stream = ev(-32767) + ev(-32767) + ev(0) + ev(32767) + ev(0) + ev(-32767, n=1)
    assert list(D.pad_presses(io.BytesIO(stream))) == ['dpad_up', 'dpad_down']
    sent = []
    m = D.Model()
    m.servo = FlagServo(opener=lambda: (sent.append, 'fake'))
    for laps in (0, 1, 1, 2, 2, 3):
        m.set('lap_info', {'laps': laps})
    m.set('lap_info', {'state': 'LOST'})                  # no 'laps': must not re-arm the raise
    m.set('lap_info', {'laps': 2})
    assert sent == [UP_US] and m.servo.state()['up'] is True
    assert m.servo.set(up=False)[0] and sent[-1] == DOWN_US
    assert m.servo.set(us=9999)[0] and sent[-1] == 2500     # clamped to a safe pulse
    bad = FlagServo(opener=lambda: (_ for _ in ()).throw(RuntimeError('no gpio')))
    ok, msg = bad.set(up=True)
    assert not ok and 'no gpio' in msg and bad.state()['error']
