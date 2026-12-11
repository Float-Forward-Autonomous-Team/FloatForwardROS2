"""Tests for the DWA local planner (boat/boat/navigation/planning/dwa.py).

Each TODO in dwa.py has tests here. They fail with NotImplementedError until you
implement that TODO, so you can work through them in order:

    cd /ws/src/boat/boat && python3 -m pytest -q test/test_dwa.py
    python3 -m pytest -q test/test_dwa.py -k clearance_at     # only one test
"""

import math
from types import SimpleNamespace

import numpy as np

from boat.navigation.planning.dwa import (
    BoatState,
    DwaConfig,
    GridView,
    along_track_m,
    choose_best,
    is_admissible,
    moving_clearance_m,
    path_deviation_m,
    path_progress_m,
    simulate_placeholder,
    static_clearance_m,
    trajectory_cost,
)
from boat.navigation.planning.path_geometry import crop_path, simplify_polyline
from boat.navigation.world_model.layers import clearance_cells


def obstacle(x, y, vx=0.0, vy=0.0, radius=1.0):
    """Build a duck-typed moving TrackedObject."""
    return SimpleNamespace(
        id="o",
        radius_m=radius,
        pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)),
        twist=SimpleNamespace(linear=SimpleNamespace(x=vx, y=vy)),
    )


def straight(x=0.0, y=0.0, speed=1.0, horizon=2.0, dt=0.5):
    """Simulate driving east from (x, y)."""
    return simulate_placeholder(BoatState(x, y, 0.0), speed, 0.0, horizon, dt)


# -- placeholder model (already passes) ------------------------------------------------


def test_placeholder_drives_straight_and_turns():
    """The unicycle placeholder moves along its heading and turns at the yaw rate."""
    trajectory = straight(horizon=2.0, dt=0.5)
    assert len(trajectory.states) == 5
    assert trajectory.points()[-1] == (2.0, 0.0)
    quarter_turn = simulate_placeholder(BoatState(0, 0, 0), 1.0, math.pi / 2, 1.0, 0.01)
    assert math.isclose(quarter_turn.states[-1].yaw, math.pi / 2, abs_tol=1e-9)
    assert quarter_turn.points()[-1][1] > 0.5  # turned left, towards +y


# -- TODO 1-3 ---------------------------------------------------------------------------


def small_grid():
    """10 x 10 cells of 0.5 m at the origin, one obstacle cell at column 5, row 5."""
    cells = np.zeros((10, 10), dtype=np.int8)
    cells[5, 5] = 100
    return GridView(clearance_cells(cells), 0.0, 0.0, 0.5)


def test_clearance_at_converts_cells_to_metres_and_rejects_outside():
    """TODO 1: two cells from the obstacle is 1 m; outside the map is 0."""
    grid = small_grid()
    assert grid.clearance_at(3.75, 2.75) == 1.0  # column 7, row 5
    assert grid.clearance_at(2.75, 2.75) == 0.0  # on the obstacle
    assert grid.clearance_at(-1.0, 2.0) == 0.0
    assert grid.clearance_at(2.0, 99.0) == 0.0


def test_static_clearance_is_the_closest_point_of_the_trajectory():
    """TODO 2: the last point is one cell (0.5 m) from the obstacle."""
    trajectory = straight(x=0.25, y=2.75, horizon=2.0, dt=0.5)
    assert static_clearance_m(trajectory, small_grid()) == 0.5


def test_moving_clearance_compares_positions_at_the_same_time():
    """TODO 3: an object crossing ahead is only close when the boat gets there."""
    trajectory = straight(horizon=4.0, dt=1.0)  # (0,0) at t=10 ... (4,0) at t=14
    crossing = obstacle(4.0, 10.0, vy=-2.0, radius=1.0)  # at (4, 2) when t=14
    assert math.isclose(moving_clearance_m(trajectory, [crossing], 10.0, 10.0), 1.0)
    assert moving_clearance_m(trajectory, [], 10.0, 10.0) == math.inf
    seen_earlier = moving_clearance_m(trajectory, [crossing], observed_at=9.0, start_time=10.0)
    assert seen_earlier < 1.0  # observed 1 s earlier, so it is 2 m further along by now


# -- TODO 4 -----------------------------------------------------------------------------


def test_admissibility_rejects_inflation_moving_objects_and_late_braking():
    """TODO 4: safe, inside inflation, near a moving object, and too fast to stop."""
    config = DwaConfig(inflation_radius_m=3.0, moving_margin_m=3.0, max_deceleration=1.0)
    trajectory = straight(speed=1.0)
    assert is_admissible(trajectory, 4.0, math.inf, config)
    assert not is_admissible(trajectory, 2.5, math.inf, config)  # inside inflation
    assert not is_admissible(trajectory, 10.0, 2.0, config)  # too close to a moving object
    # 0.2 m of room only allows sqrt(2 * 1 * 0.2) = 0.63 m/s
    assert not is_admissible(trajectory, 3.2, math.inf, config)
    assert is_admissible(straight(speed=0.5), 3.2, math.inf, config)


# -- TODO 5 -----------------------------------------------------------------------------

L_PATH = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0)]


def test_along_track_projects_onto_the_closest_segment():
    """TODO 5a: distance along the path of the closest path point."""
    assert along_track_m(L_PATH, (5.0, 3.0)) == 5.0
    assert along_track_m(L_PATH, (13.0, 5.0)) == 15.0
    assert along_track_m(L_PATH, (-4.0, 0.0)) == 0.0
    assert along_track_m([(1.0, 1.0)], (5.0, 5.0)) == 0.0


def test_progress_and_deviation_along_the_path():
    """TODO 5b/5c: driving along the path advances it; driving beside it deviates."""
    assert path_progress_m(straight(horizon=2.0), L_PATH) == 2.0
    beside = straight(y=3.0, horizon=2.0)
    assert path_progress_m(beside, L_PATH) == 2.0
    assert path_deviation_m(beside, L_PATH) == 3.0


def test_deviation_rewards_heading_back_to_the_path():
    """From beside the path, turning back must score better than carrying on beside it.

    (With the maximum over all points, the start point made both equal, and the boat
    stayed beside the path after avoiding a vessel.)
    """
    path = [(0.0, 0.0), (100.0, 0.0)]
    start = BoatState(0.0, 6.0, 0.0)
    carry_on = simulate_placeholder(start, 1.5, 0.0, 8.0, 0.25)
    turn_back = simulate_placeholder(start, 1.5, -0.1, 8.0, 0.25)  # right, towards y = 0
    assert path_deviation_m(turn_back, path) < path_deviation_m(carry_on, path)


def test_crop_and_simplify_keep_the_nearby_route_only():
    """The DWA node scores against a short, simplified piece of the global path."""
    grid_path = [(0.5 * i, 0.0) for i in range(201)]  # 100 m, one vertex per 0.5 m cell
    nearby = crop_path(grid_path, (40.0, 2.0), behind_m=5.0, ahead_m=20.0)
    assert nearby[0] == (35.0, 0.0) and nearby[-1] == (60.0, 0.0)
    assert simplify_polyline(nearby, 0.25) == [(35.0, 0.0), (60.0, 0.0)]
    # Corners survive simplification; a path ending at the boat keeps two points.
    assert simplify_polyline(L_PATH, 0.25) == L_PATH
    assert len(crop_path(grid_path, (100.0, 0.0), 5.0, 20.0)) >= 2


# -- TODO 6 -----------------------------------------------------------------------------


def test_cost_prefers_progress_staying_on_path_clearance_and_speed():
    """TODO 6: each term pushes the cost in the right direction."""
    config = DwaConfig()
    base = trajectory_cost(2.0, 0.0, 5.0, 1.0, config)
    assert trajectory_cost(3.0, 0.0, 5.0, 1.0, config) < base  # more progress
    assert trajectory_cost(2.0, 1.0, 5.0, 1.0, config) > base  # further off the path
    assert trajectory_cost(2.0, 0.0, 4.0, 1.0, config) > base  # closer to obstacles
    assert trajectory_cost(2.0, 0.0, 5.0, 1.5, config) < base  # faster
    far = trajectory_cost(2.0, 0.0, config.clearance_cap_m, 1.0, config)
    assert trajectory_cost(2.0, 0.0, config.clearance_cap_m * 5, 1.0, config) == far  # capped


# -- TODO 7 -----------------------------------------------------------------------------


def corridor(blocked):
    """Build a 40 x 20 m map at 0.5 m; optionally a block straight ahead of the boat."""
    cells = np.zeros((40, 80), dtype=np.int8)
    if blocked:
        cells[18:23, 24:29] = 100  # x 12-14.5 m, y 9-11.5 m
    return GridView(clearance_cells(cells), 0.0, 0.0, 0.5)


def test_choose_best_goes_straight_when_clear_and_turns_when_blocked():
    """TODO 7: the straight command wins on an open path and is rejected when blocked."""
    start = BoatState(5.0, 10.0, 0.0, 1.0, 0.0)
    path = [(5.0, 10.0), (35.0, 10.0)]
    commands = [(1.0, -0.3), (1.0, 0.0), (1.0, 0.3)]
    config = DwaConfig(inflation_radius_m=1.0, moving_margin_m=1.0, max_deceleration=1.0)

    clear = choose_best(start, commands, corridor(False), [], 0.0, 0.0, path, config)
    assert clear is not None and clear.yaw_rate == 0.0

    blocked = choose_best(start, commands, corridor(True), [], 0.0, 0.0, path, config)
    assert blocked is not None and blocked.yaw_rate != 0.0

    only_straight = choose_best(start, [(1.0, 0.0)], corridor(True), [], 0.0, 0.0, path, config)
    assert only_straight is None
