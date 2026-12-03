"""ROS-independent regression tests of actual callback/math bodies (not DDS tests)."""
import ast
import math
import time
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np

ROOT = Path(__file__).resolve().parents[1] / 'f1tenth_control'


def load(filename, names):
    tree = ast.parse((ROOT / filename).read_text())
    tree.body = [n for n in tree.body if isinstance(n, (ast.ClassDef, ast.FunctionDef)) and n.name in names]
    env = dict(np=np, math=math, time=time, Node=object, LaserScan=object,
               Bool=lambda **kw: NS(**kw))
    exec(compile(tree, str(ROOT / filename), 'exec'), env)
    return env


fusion = load('fusion_inputs.py', ['GyroCalibration', 'rotation_matrix', 'FusionInputs'])
D = load('disparity_extender.py', ['DisparityExtender'])['DisparityExtender']


def test_rotation():
    q = NS(x=math.sin(math.pi/4), y=0, z=0, w=math.cos(math.pi/4))
    np.testing.assert_allclose(fusion['rotation_matrix'](q) @ [0, 1, 0], [0, 0, 1], atol=1e-12)


def test_calibration_requires_time_not_just_count():
    c = fusion['GyroCalibration']()
    for i in range(100):
        assert not c.add(i*.005, .01, True)
    assert c.bias is None
    for i in range(100, 410):
        c.add(i*.005, .01, True)
    assert abs(c.bias-.01) < 1e-10


def test_moving_resets_calibration():
    c = fusion['GyroCalibration']()
    for i in range(30):
        c.add(i*.05, .01, True)
    c.add(1.5, .01, False)
    assert not c.samples and c.bias is None


def test_gap_resets_calibration():
    c = fusion['GyroCalibration']()
    c.add(1, .01, True)
    c.add(2, .01, True)
    assert len(c.samples) == 1


def controller():
    d = D.__new__(D)
    for k, v in dict(bubble_radius=.355, disparity_threshold=.25, min_stop_distance=.45,
                     max_lookahead=2.2, steering_gain=1.6, max_speed=.3, min_speed=.2,
                     max_steering_angle=.26, prev_steering=0., steering_alpha=.8,
                     front_stop_distance=.55, require_fusion_ready=True,
                     fusion_ok=True, fusion_received=time.monotonic(),
                     last_scan_stamp_ns=None, scan_timeout_ns=250_000_000).items():
        setattr(d, k, v)
    d.watchdog_clock = NS(now=lambda: NS(nanoseconds=10_000_000_000))
    d.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    d.publish_drive = lambda steering, speed: setattr(d, 'result', (steering, speed))
    d.stop = lambda reason: setattr(d, 'result', (0., 0.))
    return d


def scan(center=.8):
    a = np.deg2rad(np.arange(-85., 86.))
    r = np.full(a.shape, 4.)
    r[np.abs(a) <= np.deg2rad(10)] = center
    return NS(header=NS(stamp=NS(sec=10, nanosec=0)), ranges=r, angle_min=a[0],
              angle_increment=np.deg2rad(1), range_min=.05, range_max=10.)


def test_separate_gaps_never_select_central_obstacle():
    d = controller()
    d.scan_callback(scan())
    assert abs(d.result[0]) > .1 and d.result[1] > 0


def test_front_stop_even_when_side_open():
    d = controller()
    d.scan_callback(scan(.4))
    assert d.result[1] == 0


def test_missing_fusion_stops():
    d = controller()
    d.fusion_ok = False
    d.scan_callback(scan())
    assert d.result[1] == 0


def test_expired_fusion_heartbeat_stops():
    d = controller()
    d.fusion_received -= 1
    d.scan_callback(scan())
    assert d.result[1] == 0


def test_old_scan_stops():
    d = controller()
    m = scan()
    m.header.stamp.sec = 9
    d.scan_callback(m)
    assert d.result[1] == 0


def test_repeated_scan_stops():
    d = controller()
    d.scan_callback(scan())
    d.scan_callback(scan())
    assert d.result[1] == 0


def test_lidar_watchdog_stops():
    d = controller()
    d.last_scan_ns = 9_000_000_000
    d.check_scan_timeout()
    assert d.result[1] == 0


def test_fusion_loss_latches_until_restart():
    b = fusion['FusionInputs'].__new__(fusion['FusionInputs'])
    b.cal = NS(bias=.01)
    b.ready = True
    b.fault_latched = False
    b.p = dict(sensor_timeout=.3)
    b.fresh = lambda key: False
    b.filter_arrival = time.monotonic()
    b.warn = lambda reason: None
    b.ready_pub = NS(publish=lambda msg: None)
    b.health()
    assert b.fault_latched and not b.ready
    b.fresh = lambda key: True
    b.health()
    assert not b.ready


def test_stamp_rejects_zero_old_future_and_duplicate():
    b = fusion['FusionInputs'].__new__(fusion['FusionInputs'])
    b.p = dict(stamp_tolerance=.3)
    b.last_stamp = {'imu': 9.9}
    b.get_clock = lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    b.warn = lambda reason: None
    for sec, ns in [(0, 0), (9, 0), (11, 0), (9, 900000000)]:
        assert b.stamp_valid(NS(header=NS(stamp=NS(sec=sec, nanosec=ns))), 'imu') is None
    assert b.stamp_valid(NS(header=NS(stamp=NS(sec=10, nanosec=0))), 'imu') == 10.


def test_noisy_gyro_does_not_calibrate():
    c = fusion['GyroCalibration']()
    for i in range(100):
        c.add(i*.05, .1 if i % 2 else -.1, True)
    assert c.bias is None
