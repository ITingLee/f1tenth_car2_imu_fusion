"""Saved graph configuration and symmetric wall-clearance regression checks."""
import importlib.util
from pathlib import Path

import numpy as np
import pytest
import yaml

from test_car2_fusion import controller, scan

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('session_config', ROOT/'f1tenth_control/session_config.py')
config = importlib.util.module_from_spec(spec)
spec.loader.exec_module(config)


def make_graph(tmp_path):
    prefix = tmp_path/'track'
    (tmp_path/'track.posegraph').write_bytes(b'graph')
    (tmp_path/'track.data').write_bytes(b'scans')
    return prefix


def test_graph_requires_both_nonempty_serialized_files(tmp_path):
    prefix = make_graph(tmp_path)
    assert config.graph_prefix(prefix) == str(prefix)
    assert config.graph_prefix(str(prefix)+'.posegraph') == str(prefix)
    (tmp_path/'track.data').write_bytes(b'')
    with pytest.raises(ValueError, match='Missing or empty'):
        config.graph_prefix(prefix)
    (tmp_path/'track.data').unlink()
    with pytest.raises(ValueError):
        config.graph_prefix(prefix)


def test_localization_config_keeps_tested_frames_range_and_official_solver(tmp_path):
    official = tmp_path/'reference.yaml'
    official.write_text(yaml.safe_dump({'slam_toolbox': {'ros__parameters': {
        'solver_plugin': 'solver_plugins::CeresSolver', 'base_frame': 'base_footprint'}}}))
    p = config.localization_params(official, ROOT/'config/f1_slam.yaml',
                                   make_graph(tmp_path), [2., -3., 1.2])['slam_toolbox']['ros__parameters']
    assert p['solver_plugin'] == 'solver_plugins::CeresSolver'
    assert (p['base_frame'], p['map_frame'], p['odom_frame']) == ('base_link', 'map', 'odom')
    assert p['mode'] == 'localization' and not p['map_start_at_dock']
    assert p['map_start_pose'] == [2., -3., 1.2]
    assert p['max_laser_range'] == 4.5
    assert p['use_sim_time'] is False
    assert p['map_file_name'] == str(tmp_path/'track')


def test_bad_start_pose_rejected_before_graph_load(tmp_path):
    for pose in ([0, 0], [0, 0, float('nan')]):
        with pytest.raises(ValueError, match='three finite'):
            config.localization_params('unused', 'unused', 'unused', pose)


def test_left_wall_pushes_right_and_right_wall_pushes_left_symmetrically():
    d = controller()
    assert d.side_correction(.30, 1.) < 0
    assert d.side_correction(1., .30) > 0
    assert d.side_correction(.30, 1.) == -d.side_correction(1., .30)
    assert d.side_correction(1., 1.) == 0
    assert d.side_correction(.30, .30) == 0
    assert abs(d.side_correction(.23, 1.)) <= d.side_max_correction


def test_side_distance_is_lateral_not_slant_range():
    d = controller()
    angles = np.deg2rad(np.arange(-85., 86.))
    ranges = np.full(angles.shape, 4.)
    left = angles >= np.deg2rad(55.)
    ranges[left] = .3 / np.sin(angles[left])
    a, b = d.side_clearances(angles, ranges, np.ones(angles.shape, dtype=bool))
    assert abs(a-.3) < 1e-12
    assert b > 1.


def test_single_stray_return_does_not_trigger_wall_correction():
    d = controller()
    a, b = d.side_clearances(np.deg2rad([65., -65.]), np.array([.3, .3]), np.array([True, True]))
    assert np.isinf(a) and np.isinf(b)


def scan_with_wall(distance, side):
    msg = scan(center=3.)
    angles = msg.angle_min + np.arange(len(msg.ranges))*msg.angle_increment
    selected = side*angles >= np.deg2rad(55.)
    msg.ranges[selected] = distance/np.abs(np.sin(angles[selected]))
    return msg


def test_side_stop_is_symmetric_and_does_not_bypass_front_stop():
    for side in (1, -1):
        d = controller()
        d.scan_callback(scan_with_wall(.20, side))
        assert d.result[1] == 0
    d = controller()
    msg = scan_with_wall(.30, 1)
    angles = msg.angle_min+np.arange(len(msg.ranges))*msg.angle_increment
    msg.ranges[np.abs(angles) < np.deg2rad(10)] = .4
    d.scan_callback(msg)
    assert d.result[1] == 0
