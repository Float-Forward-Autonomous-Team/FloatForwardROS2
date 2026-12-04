"""Run the whole race day against a toy boat.

The toy is a three-degree-of-freedom catamaran with the simulated hull's surge drag and a
swivelling engine 2.37 m behind the centre. It is NOT the VRX boat: it only checks that the
race logic gets through every race, stops between them and scores sensibly.
"""

import math

import pytest

from boat.race_logic import COMMON, DEFAULTS, DONE, RaceDay, turn_direction, wrap


class Toy:
    """A toy catamaran: surge, sway and yaw, no waves."""

    def __init__(self):
        """Start at rest at the origin, heading along x."""
        self.x = self.y = self.psi = self.u = self.v = self.r = 0.0

    def step(self, thrust, angle, dt):
        """Advance by dt seconds with the engine at `angle` (positive turns to starboard)."""
        m, inertia = 300.0, 700.0
        fx, fy = thrust * math.cos(angle), thrust * math.sin(angle)
        du = (fx - (100 * self.u + 150 * abs(self.u) * self.u) + m * self.v * self.r) / m
        dv = (fy - (600 * self.v + 600 * abs(self.v) * self.v) - m * self.u * self.r) / m
        dr = (-2.37 * fy - (800 * self.r + 800 * abs(self.r) * self.r)) / inertia
        self.u, self.v, self.r = self.u + du * dt, self.v + dv * dt, self.r + dr * dt
        self.psi += self.r * dt
        c, s = math.cos(self.psi), math.sin(self.psi)
        self.x += (c * self.u - s * self.v) * dt
        self.y += (s * self.u + c * self.v) * dt


def race_day(names, seed=3, limit=1500.0):
    """Run a race day on the toy; return it and the lowest x the boat reached."""
    races = {k: dict(v) for k, v in DEFAULTS.items()}
    races["sprint"]["seed"] = seed
    day = RaceDay(names, dict(COMMON), races)
    boat, t, dt = Toy(), 0.0, 0.02
    thrust = angle = 0.0
    lowest_x = 0.0
    day.changes = []  # (phase, x, y) whenever the phase changes
    step = 0
    while t < limit and day.phase != DONE:
        boat.step(thrust, angle, dt)
        t += dt
        step += 1
        if step % 2 == 0:  # GPS at 25 Hz
            day.on_pose(boat.x, boat.y, wrap(boat.psi), t)
        if step % 5 == 0:  # commands at 10 Hz
            thrust, angle = day.command(boat.r, t)
            thrust = max(-800.0, min(2353.0, thrust))
            angle = max(-math.pi / 4, min(math.pi / 4, angle))
            if not day.changes or day.changes[-1][0] != day.phase:
                day.changes.append((day.phase, boat.x, boat.y))
        lowest_x = min(lowest_x, boat.x)
    return day, lowest_x


def test_whole_race_day_is_clean():
    """Every race finishes with every gate passed and nothing touched."""
    day, lowest_x = race_day(["slalom", "figure8", "docking", "sprint"])
    assert day.phase == DONE
    results = day.results()
    assert list(results) == ["slalom", "figure8", "docking", "sprint"]
    for result in results.values():
        assert result["status"] == "finished"
        assert result["gates_missed"] == []
        assert result["gates_passed"] == result["gates"]
        assert result["buoys_touched"] == []
    assert results["docking"]["berth_error_m"] < DEFAULTS["docking"]["stop_tolerance"]
    assert not results["docking"]["walls_touched"]
    assert lowest_x > -1.0  # never backs toward the shore behind the start


@pytest.mark.parametrize("name", ["slalom", "figure8", "docking", "sprint"])
def test_each_race_alone(name):
    """Any race can be run on its own."""
    day, _ = race_day([name])
    assert day.results()[name]["status"] == "finished"


def test_unknown_race_is_refused():
    """A typo in the race list is an error, not a silent skip."""
    with pytest.raises(ValueError):
        RaceDay(["slalom", "figure_8"], dict(COMMON), DEFAULTS)


def test_time_limit_stops_a_race():
    """A race that cannot finish is stopped at its time limit."""
    common = {**COMMON, "time_limit": 20.0, "lead_out": 0.0}
    day = RaceDay(["slalom"], common, DEFAULTS)
    boat = Toy()
    t = 0.0
    while day.phase != DONE and t < 200.0:
        t += 0.1
        day.on_pose(boat.x, boat.y, 0.0, t)  # a boat that never moves
        day.command(0.0, t)
    assert day.results()["slalom"]["status"] == "time limit"


def test_turn_direction():
    """Short way round, or back toward the race area when pointing backwards."""
    assert turn_direction(0.0, math.radians(90)) == -1
    assert turn_direction(0.0, math.radians(-90)) == 1
    assert turn_direction(5.0, math.radians(175)) == 1
    assert turn_direction(-5.0, math.radians(175)) == -1


def test_backs_out_of_the_berth_before_turning():
    """After docking the boat leaves the berth astern, and only then turns round."""
    day, _ = race_day(["docking", "sprint"])
    docking = day.runs[0]
    berth = docking.frame.to_map(*docking.course.stop[:2])
    phases = [phase for phase, _, _ in day.changes]
    assert "BACKING-OUT" in phases
    first_turn = next((x, y) for phase, x, y in day.changes if phase == "TURNING")
    half_length = DEFAULTS["docking"]["berth_length"] / 2.0
    assert math.dist(first_turn, berth) > half_length + 3.0
    assert day.results()["sprint"]["status"] == "finished"
