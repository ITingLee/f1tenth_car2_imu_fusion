"""Waypoint-mode centerline cost: closed-loop crosstrack and along-track progress."""
from pathlib import Path

import numpy as np
import pytest
import torch

from controller.hardware_mppi import HARDWARE_MPPI


EXAMPLE = Path(__file__).resolve().parents[3] / "examples" / "car1_track" / "centerline_waypoints.csv"


def write_square(path, repeat_first):
    points = np.array([
        [0.0, 0.0, 0.0],
        [10.0, 0.0, 0.0],
        [10.0, 10.0, 90.0],
        [0.0, 10.0, 180.0],
    ])
    if repeat_first:
        points = np.vstack([points, points[0]])
    np.savetxt(path, points, delimiter=",")


@pytest.fixture(scope="module")
def square_ctrl(tmp_path_factory):
    path = tmp_path_factory.mktemp("track") / "square.csv"
    write_square(path, repeat_first=True)
    return HARDWARE_MPPI(device="cpu", mode="waypoint", waypoint_file=str(path))


@pytest.fixture(scope="module")
def reactive_ctrl():
    return HARDWARE_MPPI(device="cpu", mode="reactive")


def tracking_sum(ctrl, xy, speed):
    steps = xy.shape[0]
    state = torch.zeros((1, steps, 3))
    state[0, :, :2] = torch.as_tensor(xy, dtype=torch.float32)
    control = torch.zeros((1, steps, 2))
    control[..., 0] = speed
    previous = torch.zeros((1, steps))
    return ctrl.loss_batch(state, control, previous).sum()


def test_reactive_mode_keeps_speed_cost(reactive_ctrl):
    horizon = reactive_ctrl.horizon
    state = torch.zeros((2, horizon, 3))
    control = torch.zeros((2, horizon, 2))
    control[..., 0] = 1.0
    previous = torch.zeros((2, horizon))
    cost = reactive_ctrl.loss_batch(state, control, previous)
    # (1.0 - 1.5)^2 * progress_weight, steering rate is zero.
    assert torch.allclose(cost, torch.full_like(cost, 0.5))


def test_waypoint_file_is_required():
    with pytest.raises(ValueError, match="waypoint_file"):
        HARDWARE_MPPI(device="cpu", mode="waypoint", waypoint_file="")


def test_unknown_mode_is_rejected():
    with pytest.raises(ValueError, match="mode"):
        HARDWARE_MPPI(device="cpu", mode="explore")


def test_square_loop_drops_repeated_endpoint_and_closes(square_ctrl):
    assert square_ctrl.waypoint_count == 4
    assert square_ctrl.track_length == pytest.approx(40.0)
    crosstrack, arc = square_ctrl.project_track(square_ctrl._wp)
    assert torch.all(crosstrack < 1e-4)
    assert torch.all(square_ctrl.arc_delta(arc, square_ctrl._s).abs() < 1e-3)


def test_square_without_duplicate_still_closes(tmp_path):
    path = tmp_path / "open_rows.csv"
    write_square(path, repeat_first=False)
    ctrl = HARDWARE_MPPI(device="cpu", mode="waypoint", waypoint_file=str(path))
    midpoint = torch.tensor([0.0, 5.0])
    crosstrack, arc = ctrl.project_track(midpoint)
    assert float(crosstrack) == pytest.approx(0.0, abs=1e-4)
    assert float(arc) == pytest.approx(35.0, abs=1e-3)


def test_crosstrack_is_distance_to_the_segment(square_ctrl):
    point = torch.tensor([5.0, 0.25])
    crosstrack, arc = square_ctrl.project_track(point)
    assert float(crosstrack) == pytest.approx(0.25, abs=1e-4)
    assert float(arc) == pytest.approx(5.0, abs=1e-3)


def test_progress_crosses_the_start_line(square_ctrl):
    # (0, 0.2) is 0.2 m before the end of the loop. (0.2, 0) is 0.2 m after it.
    _, before = square_ctrl.project_track(torch.tensor([0.0, 0.2]))
    _, after = square_ctrl.project_track(torch.tensor([0.2, 0.0]))
    advance = square_ctrl.arc_delta(after, before)
    assert float(before) == pytest.approx(39.8, abs=1e-3)
    assert float(after) == pytest.approx(0.2, abs=1e-3)
    assert float(advance) == pytest.approx(0.4, abs=1e-3)
    short = square_ctrl.arc_delta(torch.tensor(39.0), torch.tensor(1.0))
    assert float(short) == pytest.approx(-2.0, abs=1e-3)


def test_forward_progress_beats_stopping_and_crosstrack(square_ctrl):
    square_ctrl.update_track_reference(torch.tensor([5.0, 0.0, 0.0]))
    assert square_ctrl._cte_ref == pytest.approx(0.0, abs=1e-4)
    assert float(square_ctrl._s_ref) == pytest.approx(5.0, abs=1e-3)
    # Stride 4 scores x = 5.1 and 5.5. Advances are 0.1 m and 0.4 m at 2 m/s.
    forward = np.stack([np.linspace(5.1, 5.8, 8), np.zeros(8)], axis=1)
    backward = np.stack([np.linspace(4.9, 4.2, 8), np.zeros(8)], axis=1)
    stopped = np.tile([5.0, 0.0], (8, 1))
    offset = forward.copy()
    offset[:, 1] = 0.3
    forward_cost = tracking_sum(square_ctrl, forward, speed=2.0)
    backward_cost = tracking_sum(square_ctrl, backward, speed=2.0)
    stopped_cost = tracking_sum(square_ctrl, stopped, speed=0.0)
    offset_cost = tracking_sum(square_ctrl, offset, speed=2.0)
    assert float(forward_cost) == pytest.approx(-1.0, abs=1e-3)
    assert float(stopped_cost) == pytest.approx(0.0, abs=1e-4)
    assert float(backward_cost) == pytest.approx(1.0, abs=1e-3)
    assert forward_cost < stopped_cost < backward_cost
    assert offset_cost > forward_cost


def test_projection_jump_cannot_buy_a_lap(square_ctrl):
    square_ctrl._s_ref.zero_()
    jumped = np.array([[5.0, 0.0]])
    # Speed covers 0.02 m, so a 5 m nearest-point jump is clipped to the step.
    cost = tracking_sum(square_ctrl, jumped, speed=0.4)
    assert float(cost) == pytest.approx(-0.05, abs=1e-3)


def test_example_centerline_is_a_closed_loop():
    rows = [line for line in EXAMPLE.read_text().splitlines() if line.strip()]
    assert len(rows) == 253
    ctrl = HARDWARE_MPPI(device="cpu", mode="waypoint", waypoint_file=str(EXAMPLE))
    assert ctrl.waypoint_count == 252
    assert ctrl.track_length > 10.0
    crosstrack, arc = ctrl.project_track(ctrl._wp)
    assert float(crosstrack.max()) < 1e-3
    assert float(ctrl.arc_delta(arc, ctrl._s).abs().max()) < 1e-2
    closing = (ctrl._wp[0] + ctrl._wp[-1]) * 0.5
    closing_error, _ = ctrl.project_track(closing)
    assert float(closing_error) < 1e-3


def test_rejects_a_csv_without_yaw(tmp_path):
    path = tmp_path / "xy_only.csv"
    np.savetxt(path, np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]]), delimiter=",")
    with pytest.raises(ValueError, match="yaw"):
        HARDWARE_MPPI(device="cpu", mode="waypoint", waypoint_file=str(path))
