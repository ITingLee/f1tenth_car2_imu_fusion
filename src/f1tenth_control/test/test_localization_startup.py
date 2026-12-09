"""Startup gating for saved-map localization, without ROS or a live EKF."""
import ast
import math
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[1]/'f1tenth_control/localization_startup.py'
LAUNCH = Path(__file__).resolve().parents[1]/'launch/car_saved_localization.launch.py'
tree = ast.parse(SOURCE.read_text())
tree.body = [n for n in tree.body if isinstance(n, ast.FunctionDef)]
env = dict(math=math)
exec(compile(tree, str(SOURCE), 'exec'), env)
startup_pose = env['startup_pose']
gate_open = env['gate_open']
note_stable = env['note_stable']
wait_reason = env['wait_reason']
scan_tf_usable = env['scan_tf_usable']
transition_for = env['transition_for']


def test_origin_pose_is_map_frame_identity():
    pose = startup_pose(0., 0., 0.)
    assert pose['frame'] == 'map'
    assert (pose['x'], pose['y'], pose['z']) == (0., 0., 0.)
    assert (pose['qx'], pose['qy'], pose['qz'], pose['qw']) == (0., 0., 0., 1.)


def test_yaw_is_applied_about_z():
    pose = startup_pose(1., -2., math.pi/2)
    assert (pose['x'], pose['y']) == (1., -2.)
    assert abs(pose['qz']-math.sin(math.pi/4)) < 1e-12
    assert abs(pose['qw']-math.cos(math.pi/4)) < 1e-12
    assert abs(pose['qx']) < 1e-12 and abs(pose['qy']) < 1e-12


def test_nonfinite_pose_rejected():
    try:
        startup_pose(0., float('nan'), 0.)
    except ValueError as exc:
        assert 'finite' in str(exc)
    else:
        raise AssertionError('nonfinite pose was accepted')


def test_gate_requires_fresh_fusion_and_transform_history():
    assert gate_open(True, 0.1, True, 0.5)
    assert not gate_open(False, 0.1, True, 0.5)
    assert not gate_open(True, None, True, 0.5)
    assert not gate_open(True, 0.6, True, 0.5)
    assert not gate_open(True, 0.1, False, 0.5)


def test_stability_resets_when_the_gate_drops():
    ready, since = note_stable(None, 10., 1., True)
    assert not ready and since == 10.
    ready, since = note_stable(since, 10.4, 1., True)
    assert not ready and since == 10.
    ready, since = note_stable(since, 11., 1., False)
    assert not ready and since is None
    ready, since = note_stable(None, 12., 1., True)
    ready, since = note_stable(since, 13., 1., True)
    assert ready and since == 12.


def test_scan_tf_accepts_a_sample_older_than_one_scan():
    # A 20 Hz EKF stamp is often ~70 ms old. History behind that stamp is what matters.
    assert scan_tf_usable(0.073, True)
    assert not scan_tf_usable(0.073, False)
    assert not scan_tf_usable(0.25, True)
    assert not scan_tf_usable(-0.1, True)
    assert not scan_tf_usable(None, True)


def test_wait_reason_names_the_closed_gate():
    assert 'fusion' in wait_reason(False, None, False, 0.5).lower()
    assert 'lidar' in wait_reason(True, 0.1, False, 0.5).lower()
    assert wait_reason(True, 0.1, True, 0.5) == ''


def test_slam_advances_unconfigured_then_inactive_then_stops():
    assert transition_for(1) == 1  # unconfigured -> configure
    assert transition_for(2) == 3  # inactive -> activate
    assert transition_for(3) is None


def test_launch_holds_slam_until_startup_publishes_the_origin():
    text = LAUNCH.read_text()
    assert "'autostart': 'false'" in text
    assert 'localization_startup' in text
    assert "executable='slam_pose'" in text
