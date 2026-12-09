"""Geometric checks for the offline centerline generator (no ROS required)."""
import importlib.util
from pathlib import Path

import numpy as np

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'extract_centerline.py'
spec = importlib.util.spec_from_file_location('extract_centerline', SCRIPT)
centerline = importlib.util.module_from_spec(spec)
spec.loader.exec_module(centerline)


def test_clearance_tree_matches_all_cell_squares():
    rng = np.random.default_rng(43)
    blocked = np.unique(rng.integers(-2, 23, size=(200, 2)), axis=0).astype(float)
    points = rng.uniform(-4, 25, size=(400, 2))
    delta = np.maximum(np.abs(points[:, None, :]-blocked[None, :, :])-.5, 0.)
    expected = np.sqrt((delta**2).sum(axis=2)).min(axis=1)*.05
    np.testing.assert_allclose(centerline.clearance(points, blocked, .05), expected,
                               rtol=1e-12, atol=1e-12)


def test_circle_steering_matches_bicycle_radius():
    t = np.linspace(0, 2*np.pi, 120, endpoint=False)
    radius = 1.7
    points = np.column_stack([radius*np.cos(t), radius*np.sin(t)])/.05
    expected = np.arctan(.33/radius)
    np.testing.assert_allclose(centerline.steering_angles(points, .05, .33), expected,
                               atol=1e-12)
    np.testing.assert_allclose(centerline.steering_angles(points[::-1], .05, .33),
                               -expected, atol=1e-12)


def test_duplicate_points_do_not_report_zero_steering():
    points = np.array([[0., 0.], [1., 0.], [1., 0.], [0., 1.]])
    assert np.max(np.abs(centerline.steering_angles(points, 1., .33))) == np.pi/2


def test_smoothing_reduces_bends_without_cutting_blocked_cells():
    # Wavy loop in an annular corridor. Both walls and the image border remain
    # blocked; this checks the whole polyline rather than its waypoints alone.
    yy, xx = np.mgrid[:81, :81]
    radius = np.hypot(xx-40., yy-40.)
    free = (radius > 18.) & (radius < 35.)
    blocked = np.argwhere(~np.pad(free, 1, constant_values=False))[:, ::-1]-1.
    t = np.linspace(0, 2*np.pi, 180, endpoint=False)
    r = 26.+1.4*np.sin(12*t)
    points = np.column_stack([40.+r*np.cos(t), 40.+r*np.sin(t)])
    original = points.copy()
    best, sigma, before = centerline.smooth_loop(points, blocked, .05, .225, .33, .45)
    after = centerline.steering_angles(best, .05, .33)
    minimum, _, _ = centerline.validate_loop(best, blocked, .05)
    assert sigma > 0
    assert np.max(np.abs(after)) < .6*np.max(np.abs(before))
    assert minimum >= .225
    np.testing.assert_array_equal(points, original)
    unchanged, sigma, _ = centerline.smooth_loop(points, blocked, .05, .225, .33, 0.)
    np.testing.assert_array_equal(unchanged, points)
    assert sigma == 0


def test_impossible_clearance_does_not_accept_a_smoothed_candidate():
    t = np.linspace(0, 2*np.pi, 60, endpoint=False)
    points = np.column_stack([10.+5*np.cos(t), 10.+5*np.sin(t)])
    blocked = np.array([[10., 10.]])
    best, sigma, _ = centerline.smooth_loop(points, blocked, .05, 10., .33, .2)
    np.testing.assert_array_equal(best, points)
    assert sigma == 0
