"""ROS-independent regression tests of actual callback/math bodies (not DDS tests)."""
import ast
import copy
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


fusion = load('fusion_inputs.py', ['GyroCalibration', 'rotation_matrix', 'gyro_to_si', 'FusionInputs'])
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
    d.side_target_clearance = .45
    d.side_stop_distance = .22
    d.side_steering_gain = .65
    d.side_max_correction = .08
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


# Message doubles exercise full input callbacks, not just the helper formulas.
def imu_output():
    return NS(header=None, orientation_covariance=[0.]*9,
              linear_acceleration_covariance=[0.]*9, angular_velocity=NS(z=0.),
              angular_velocity_covariance=[0.]*9)


fusion.update(copy=copy, Imu=imu_output, Time=lambda: None,
              TransformException=LookupError)


def bridge():
    b = fusion['FusionInputs'].__new__(fusion['FusionInputs'])
    b.p = dict(imu_frame_override='', gyro_units='rad_s', base_frame='base_link',
               sensor_timeout=.3, gyro_variance_floor=.0025, wheel_variance_floor=.04, wheel_vx_sign=1.0)
    b.imu_frame_seen = None
    b.last_stamp = {}
    b.last_arrival = {'odom': time.monotonic()}
    b.velocity = 0.
    b.odom_rate = 0.
    b.cal = fusion['GyroCalibration']()
    b.cal.bias = .01
    b.warn = lambda reason: None
    b.get_logger = lambda: NS(info=lambda message: None)
    b.stamp_valid = lambda msg, key: msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
    b.tf = NS(lookup_transform=lambda base, child, stamp:
              NS(transform=NS(rotation=NS(x=0., y=0., z=0., w=1.))))
    b.imu_pub = NS(publish=lambda msg: setattr(b, 'imu_output', msg))
    b.odom_pub = NS(publish=lambda msg: setattr(b, 'odom_output', msg))
    return b


def imu_message(frame='base_link', z=1., stamp=10.):
    return NS(header=NS(frame_id=frame, stamp=NS(sec=int(stamp), nanosec=int((stamp%1)*1e9))),
              angular_velocity=NS(x=0., y=0., z=z),
              angular_velocity_covariance=[1., 0., 0., 0., 1., 0., 0., 0., 1.])


def test_degrees_conversion_and_covariance():
    g, cov = fusion['gyro_to_si']([0, 0, 90], np.eye(3)*4, 'deg_s')
    assert abs(g[2]-math.pi/2) < 1e-12
    assert abs(cov[2, 2]-4*(math.pi/180)**2) < 1e-12


def test_bad_units_rejected():
    try:
        fusion['gyro_to_si']([0, 0, 1], np.eye(3), 'guess')
    except ValueError:
        return
    assert False, 'Unknown units must fail explicitly'


def test_empty_frame_without_override_rejected():
    b = bridge()
    b.imu_cb(imu_message(frame=''))
    assert not hasattr(b, 'imu_output')
    assert 'imu' not in b.last_arrival


def test_empty_frame_with_verified_override_and_degrees():
    b = bridge()
    b.p.update(imu_frame_override='verified_imu', gyro_units='deg_s')
    b.imu_cb(imu_message(frame='', z=90.))
    assert abs(b.imu_output.angular_velocity.z-(math.pi/2-.01)) < 1e-12
    assert b.imu_frame_seen == 'verified_imu'
    assert b.imu_output.header.frame_id == 'base_link'


def test_override_does_not_replace_nonempty_header():
    b = bridge()
    b.p['imu_frame_override'] = 'unused'
    b.imu_cb(imu_message(frame='real_imu'))
    assert b.imu_frame_seen == 'real_imu'


def test_frame_change_does_not_reuse_calibration():
    b = bridge()
    b.imu_cb(imu_message())
    old = b.imu_output
    stamp = b.last_stamp['imu']
    b.imu_cb(imu_message(frame='different_imu', stamp=11.))
    assert b.imu_output is old
    assert b.last_stamp['imu'] == stamp


def test_unavailable_gyro_rejected():
    b = bridge()
    m = imu_message()
    m.angular_velocity_covariance[0] = -1.
    b.imu_cb(m)
    assert not hasattr(b, 'imu_output')


def test_unknown_covariance_uses_variance_floor():
    b = bridge()
    b.p['gyro_units'] = 'deg_s'
    m = imu_message()
    m.angular_velocity_covariance = [0.]*9
    b.imu_cb(m)
    assert b.imu_output.angular_velocity_covariance[8] == .0025


def test_full_callback_rotates_source_y_into_body_z():
    b = bridge()
    b.p['gyro_units'] = 'deg_s'
    b.tf = NS(lookup_transform=lambda *args:
              NS(transform=NS(rotation=NS(x=math.sin(math.pi/4), y=0., z=0., w=math.cos(math.pi/4)))))
    m = imu_message(frame='sideways_imu', z=0.)
    m.angular_velocity.y = 90.
    b.imu_cb(m)
    assert abs(b.imu_output.angular_velocity.z-(math.pi/2-.01)) < 1e-12


def test_degrees_input_calibration_in_radians():
    b = bridge()
    b.p['gyro_units'] = 'deg_s'
    b.cal = fusion['GyroCalibration'](duration=.1, min_samples=3)
    for i in range(4):
        b.imu_cb(imu_message(z=.01*180/math.pi, stamp=10+i*.05))
    assert abs(b.cal.bias-.01) < 1e-12
    assert abs(b.imu_output.angular_velocity.z) < 1e-12


def test_wheel_covariance_floor_and_body_frame():
    b = bridge()
    m = NS(header=NS(stamp=NS(sec=10, nanosec=0)), child_frame_id='base_link',
           twist=NS(twist=NS(linear=NS(x=.2, y=0.), angular=NS(z=.1)), covariance=[0.]*36))
    b.odom_cb(m)
    assert b.odom_output.twist.covariance[0] == .04
    assert m.twist.covariance[0] == 0.


def test_wrong_wheel_child_frame_rejected():
    b = bridge()
    m = NS(header=NS(stamp=NS(sec=10, nanosec=0)), child_frame_id='wrong',
           twist=NS(twist=NS(linear=NS(x=.2, y=0.), angular=NS(z=.1)), covariance=[0.]*36))
    b.odom_cb(m)
    assert not hasattr(b, 'odom_output')


def test_car2_wheel_sign_changes_only_fused_vx_and_covariance():
    b = bridge()
    b.p['wheel_vx_sign'] = -1.0
    covariance = np.eye(6)*.1
    covariance[0, 5] = covariance[5, 0] = .02
    m = NS(header=NS(stamp=NS(sec=10, nanosec=0)), child_frame_id='base_link',
           twist=NS(twist=NS(linear=NS(x=-.6, y=.01), angular=NS(z=.2)), covariance=list(covariance.flat)))
    b.odom_cb(m)
    assert b.odom_output.twist.twist.linear.x == .6
    assert b.odom_output.twist.twist.angular.z == .2
    assert b.odom_output.twist.covariance[5] == -.02
    assert b.odom_output.twist.covariance[30] == -.02
    assert m.twist.twist.linear.x == -.6
    assert m.twist.covariance[5] == .02


def test_car1_keeps_original_vx():
    b = bridge()
    m = NS(header=NS(stamp=NS(sec=10, nanosec=0)), child_frame_id='base_link',
           twist=NS(twist=NS(linear=NS(x=.6, y=0.), angular=NS(z=.2)), covariance=[0.]*36))
    b.odom_cb(m)
    assert b.odom_output.twist.twist.linear.x == .6
