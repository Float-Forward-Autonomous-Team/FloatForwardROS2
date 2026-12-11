"""Dynamic Window Approach (DWA): simulate candidate commands, reject unsafe ones, pick the best.

This module is pure Python (no ROS), so every piece can be unit-tested in
`boat/test/test_dwa.py`. The ROS node that uses it is `dwa_local_planner.py`.

One planning step, as `choose_best` will run it:

    for each candidate command (speed, yaw_rate) from the dynamic window:
        trajectory = simulate(start, speed, yaw_rate, horizon, dt)     # where would we go?
        measure it: clearance to static and moving obstacles, progress, deviation
        if not is_admissible(...): skip it                             # would it be unsafe?
        cost = trajectory_cost(...)                                    # how good is it?
    return the trajectory with the lowest cost (None if all were unsafe)

Conventions: map frame, metres, seconds, radians; yaw 0 = +x (east),
positive yaw rate = counter-clockwise (turning left).

What is already done and what is yours:
    done  BoatState, Trajectory, DwaConfig, CostWeights   (data containers)
    done  simulate_placeholder                            (to be replaced by Control's model)
    TODO  1  GridView.clearance_at
    TODO  2  static_clearance_m
    TODO  3  moving_clearance_m
    TODO  4  is_admissible
    TODO  5  along_track_m, path_progress_m, path_deviation_m
    TODO  6  trajectory_cost
    TODO  7  choose_best
Work in that order: each step only uses the ones before it, and each has tests.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np

from boat.navigation.planning.path_geometry import distance_to_polyline  # noqa: F401  (TODO 5c)
from boat.navigation.world_model.objects import predict  # noqa: F401  (used in TODO 3)

if TYPE_CHECKING:  # only for the annotations; the tests pass duck-typed objects instead
    from boat_interfaces.msg import TrackedObject

Point = tuple[float, float]  # (x, y) in the map frame, metres
Path = list[Point]  # a polyline, e.g. the global path
Command = tuple[float, float]  # (speed m/s, yaw_rate rad/s)

# --------------------------------------------------------------------------------------
# Data containers (done)
# --------------------------------------------------------------------------------------


@dataclass(frozen=True)
class BoatState:
    """Boat state in the map frame: position, heading, forward speed and turn rate."""

    x: float
    y: float
    yaw: float
    speed: float = 0.0
    yaw_rate: float = 0.0


@dataclass(frozen=True)
class Trajectory:
    """The states the boat would pass through if it held one command for the horizon.

    `states[0]` is the start state; `states[i]` is the state `i * dt` seconds later.
    """

    speed: float  # the commanded forward speed that produced this trajectory
    yaw_rate: float  # the commanded turn rate
    dt: float
    states: tuple[BoatState, ...]

    def points(self) -> list[Point]:
        """Return the (x, y) positions, start included."""
        return [(state.x, state.y) for state in self.states]


@dataclass(frozen=True)
class CostWeights:
    """How much each term matters in `trajectory_cost`. Tune these in simulation."""

    progress: float = 1.0  # reward for moving forward along the global path
    # Penalty for ending away from the global path. In closed-loop simulation, 0.4 and
    # above made the boat follow a slow vessel at its speed instead of overtaking it;
    # 0.2 overtook but barely returned to the path afterwards. 0.3 does both.
    path_deviation: float = 0.3
    clearance: float = 0.5  # penalty for passing close to obstacles
    speed: float = 0.2  # reward for going fast


@dataclass(frozen=True)
class DwaConfig:
    """Everything `choose_best` needs besides the inputs that change every step."""

    horizon_s: float = 8.0  # how far ahead each candidate is simulated
    dt: float = 0.25  # simulation step
    inflation_radius_m: float = 3.0  # same value as the global planner (shared launch arg)
    # Minimum gap from the boat's CENTRE to a moving object's edge. The WAM-V is ~4.9 m
    # long, so 3 m left under 1 m between hulls; 5 m leaves about 2.5 m.
    moving_margin_m: float = 5.0
    max_deceleration: float = 0.5  # m/s^2 the boat can brake with, for the stopping check
    clearance_cap_m: float = 10.0  # clearances beyond this count as "far enough"
    weights: CostWeights = field(default_factory=CostWeights)


# --------------------------------------------------------------------------------------
# Trajectory simulation (placeholder, done)
# --------------------------------------------------------------------------------------


def simulate_placeholder(
    start: BoatState, speed: float, yaw_rate: float, horizon_s: float, dt: float
) -> Trajectory:
    """Simulate holding (speed, yaw_rate) exactly, from the first instant. PLACEHOLDER model.

    A "unicycle": the boat moves `speed * dt` along its heading, then turns by
    `yaw_rate * dt`. Real boats accelerate gradually, drift sideways in turns,
    and with one engine cannot turn while stopped. Control will provide a better
    model with the same signature; `choose_best` takes the model as a parameter
    so it can be swapped without changing anything else.
    """
    steps = max(1, round(horizon_s / dt))
    x, y, yaw = start.x, start.y, start.yaw
    states = [BoatState(x, y, yaw, speed, yaw_rate)]
    for _ in range(steps):
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        yaw = math.atan2(math.sin(yaw + yaw_rate * dt), math.cos(yaw + yaw_rate * dt))
        states.append(BoatState(x, y, yaw, speed, yaw_rate))
    return Trajectory(speed, yaw_rate, dt, tuple(states))



@dataclass(frozen=True)
class GridView:
    """The static map's clearance field and where it sits in the map frame.

    `clearance` comes from `world_model.layers.clearance_cells`: a numpy array of
    shape (height, width), ROS row order (row 0 = smallest y), values in CELLS.
    """

    clearance: np.ndarray
    origin_x: float
    origin_y: float
    resolution: float

    def clearance_at(self, x: float, y: float) -> float:
        """Return the distance in METRES from (x, y) to the nearest obstacle; 0 outside the map.

        """
        col = math.floor((x - self.origin_x) / self.resolution)
        row = math.floor((y - self.origin_y) / self.resolution)
        if (col < 0 or row < 0):
            return 0.0
        height, width = self.clearance.shape  # numpy shape is (rows, columns)
        if col >= width or row >= height:
            return 0.0
        return self.clearance[row, col] * self.resolution


def static_clearance_m(trajectory: Trajectory, grid: GridView) -> float:
    """Return the smallest clearance, in metres, at any point of the trajectory.
    """

    return min([grid.clearance_at(*p) for p in trajectory.points()])


def moving_clearance_m(
    trajectory: Trajectory,
    obstacles: list["TrackedObject"],
    observed_at: float,
    start_time: float,
) -> float:
    """Return the smallest gap, in metres, between the boat and any moving object's edge.

    `obstacles` are `boat_interfaces/TrackedObject`s (from /world_model/moving_objects),
    seen at time `observed_at`. The trajectory starts at `start_time`.
    """
    if obstacles == []:
        return math.inf
    gaps = []
    for i, state  in enumerate(trajectory.states):
        t = start_time + i * trajectory.dt
        for obs in obstacles:
            (ox, oy) = predict(obs, observed_at, t)
            gap = math.dist((state.x, state.y), (ox, oy)) - obs.radius_m
            gaps.append(gap)
    return min(gaps)



def is_admissible(
    trajectory: Trajectory, static_clearance: float, moving_clearance: float, config: DwaConfig
) -> bool:
    """Return whether the trajectory is safe enough to be considered at all.
    """
    free = min(static_clearance - config.inflation_radius_m,
                          moving_clearance - config.moving_margin_m)
    
    if (
        static_clearance < config.inflation_radius_m
        or moving_clearance < config.moving_margin_m
        or trajectory.speed > math.sqrt(2 * config.max_deceleration * free)
    ):
        return False
    return True




def along_track_m(path: Path, point: Point) -> float:
    """Return how far along `path` (metres from its start) the closest point to `point` is.
    """
    
    if len(path) < 2:  
        return 0.0

    segments = list(zip(path, path[1:])) 
    lengths = [math.dist(start, end) for start, end in segments]
    cumulative = [0.0]
    for length in lengths:
        cumulative.append(cumulative[-1] + length)

    px, py = point
    best_distance = math.inf  
    best_along = 0.0  

    
    for index, (start, end) in enumerate(segments):
        if lengths[index] == 0.0: 
            continue
        dx, dy = end[0] - start[0], end[1] - start[1]
        
        t = ((px - start[0]) * dx + (py - start[1]) * dy) / lengths[index] ** 2
        t = max(0.0, min(1.0, t))
        projected = (start[0] + t * dx, start[1] + t * dy)
        distance = math.dist(point, projected)
        if distance < best_distance:
            best_distance = distance
            best_along = cumulative[index] + t * lengths[index]

    return best_along


def path_progress_m(trajectory: Trajectory, path: Path) -> float:
    """Return how many metres the trajectory advances along the path (negative = backwards).
    """
    points = trajectory.points()  
    return along_track_m(path, points[-1]) - along_track_m(path, points[0])


def path_deviation_m(trajectory: Trajectory, path: Path) -> float:
    """Return the distance between the trajectory's END and the path.
    """
    end = trajectory.states[-1]
    return distance_to_polyline((end.x, end.y), path)


def trajectory_cost(
    progress: float, deviation: float, clearance: float, speed: float, config: DwaConfig
) -> float:
    """Return one number for an admissible trajectory: LOWER is better.
    """
    progress = config.weights.progress * progress
    deviation = config.weights.path_deviation * deviation
    clearance = config.weights.clearance * (config.clearance_cap_m - min(clearance, config.clearance_cap_m))
    speed = config.weights.speed * speed

    cost = deviation + clearance - progress - speed
    return cost

def choose_best(
    start: BoatState,
    commands: list[Command],
    grid: GridView,
    obstacles: list["TrackedObject"],
    observed_at: float,
    now: float,
    path: Path,
    config: DwaConfig,
    simulate: Callable[[BoatState, float, float, float, float], Trajectory] = simulate_placeholder,
) -> Trajectory | None:
    """Return the lowest-cost admissible Trajectory, or None if every candidate is unsafe.

    """
    min_cost = math.inf
    best_trajectory = None
    for command in commands:
        trajectory = simulate(start, command[0], command[1], config.horizon_s, config.dt)
        static = static_clearance_m(trajectory, grid)
        moving = moving_clearance_m(trajectory, obstacles, observed_at, start_time=now)
        if not is_admissible(trajectory, static, moving, config): 
            continue
        cost = trajectory_cost(path_progress_m(trajectory, path), path_deviation_m(trajectory, path),
                                min(static, moving), command[0], config)
        if cost < min_cost:
            min_cost = cost
            best_trajectory = trajectory

    return best_trajectory