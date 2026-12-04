"""Run a race day: the races one after another, with the boat brought to rest between them.

Plain Python, no ROS, so the whole day can be run against a toy boat in the unit tests.
The race_day node feeds it the boat's position and turn rate, and sends its engine
commands to the boat.

Frames, all in metres with y to port:
- race_map: origin at the boat's centre at the first GPS fix, x along its heading then.
- one course frame per race, placed at the boat's centre just before that race starts,
  x along its heading (plus the course bearing). See race_courses.py.

Between races the boat stops, turns back to the race_map heading if it points the other
way (in sydney_regatta the shore is just behind the start), and waits for the next start.
It never drives home: each course is placed where the boat has stopped.
"""

import math
import random

from boat.race_courses import RACES, TITLES, build_race, path_lengths, wall_points
from boat.slalom_course import Referee, hits_boat, pursue, smooth, wrap

# The day's phases
WAITING, LEAD_OUT, BACKING_OUT, BRAKING, TURNING, SETTLING, RACE, DONE = (
    "WAITING",
    "LEAD-OUT",
    "BACKING-OUT",
    "BRAKING",
    "TURNING",
    "SETTLING",
    "RACE",
    "DONE",
)
# One race's states
UP_NEXT, COUNTDOWN, RACING, FINISHED = "UP NEXT", "COUNTDOWN", "RACING", "FINISHED"

# Shared by every race; a race's own section can override any of them.
COMMON = {
    "thrust": 1000.0,  # N, racing thrust where the speed is not controlled
    "lookahead": 6.0,  # m, how far ahead on the path to aim
    "heading_gain": 1.2,  # rad of engine angle per rad of heading error
    "yaw_rate_gain": 0.6,  # rad of engine angle per rad/s, damps the turn
    "max_steer_deg": 40.0,  # AI Class rule A_6: at least 40 degrees each side
    "start_delay": 3.0,  # s from placing a course to the start
    "time_limit": 300.0,  # s per race, then it is stopped
    "boat_length": 4.9,  # m, for touch checks
    "boat_width": 2.4,  # m
    # between races
    "lead_out": 30.0,  # m driven straight out before the first race (0: race from the start)
    "transit_speed": 1.5,  # m/s on the lead-out
    "brake_gain": 800.0,  # N per m/s of speed when braking
    "brake_thrust": 600.0,  # N, most thrust used to brake
    "turn_thrust": 500.0,  # N while turning back to the race area
    "turn_from_deg": 60.0,  # turn back if the bow points further than this off the race area
    "turn_until_deg": 15.0,  # stop turning this close to it
    "settle_time": 3.0,  # s at rest before a course is placed
    "back_out_thrust": 400.0,  # N astern, to leave the berth after docking
    "back_out_clear": 5.0,  # m beyond the berth's mouth before turning
    # speed control (docking, lead-out); feed-forward from the simulated hull's drag
    "drag_linear": 100.0,  # N per m/s, boat_params xU
    "drag_quadratic": 150.0,  # N per (m/s)^2, boat_params xUU
    "speed_gain": 600.0,  # N per m/s of speed error
    "max_forward": 1500.0,  # N
    "max_reverse": 800.0,  # N
    "decel": 0.3,  # m/s^2, planned slowing down before a stop
}

DEFAULTS = {
    "slalom": {
        "buoy_count": 4,
        "buoy_spacing": 22.0,  # MEBC 2025: 20-25
        "first_buoy": 20.0,
        "start_line": 8.0,
        "clearance": 4.0,
        "buoy_radius": 0.35,
        "course_bearing_deg": 0.0,
    },
    "figure8": {
        "first_mark": 25.0,
        "mark_distance": 40.0,  # [TODO] real distance not published
        "start_line": 8.0,
        "loop_radius": 8.0,
        "mark_radius": 0.35,
        "course_bearing_deg": 0.0,
    },
    "docking": {
        "entry_distance": 12.0,
        "entry_half_width": 4.0,
        "turn_mark": 35.0,
        "clearance": 5.0,
        "berth_length": 8.0,  # [TODO] berth size not published
        "berth_width": 5.5,
        "mark_radius": 0.35,
        "entry_radius": 0.25,
        "cruise_speed": 1.5,  # m/s
        "stop_tolerance": 1.5,  # m from the berth's centre that counts as docked
        "stop_speed": 0.15,  # m/s that counts as stopped
        "stop_hold": 1.0,  # s it must stay stopped
        "give_up": 45.0,  # s after the berth entrance without docking
        "course_bearing_deg": 0.0,
    },
    "sprint": {
        "distance": 150.0,  # MEBC 2026: under 740 m; kept short for the sydney_regatta lake
        "bearing_range_deg": 20.0,  # bearing drawn at random within +-this, told at the start
        "seed": -1,  # -1: a new bearing every time
        "start_line": 8.0,
        "finish_radius": 5.0,  # m from the buoy's centre
        "target_radius": 1.1,
    },
}


def clamp(value, low, high):
    """Return value limited to [low, high]."""
    return max(low, min(high, value))


def speed_thrust(v_target, v, p):
    """Return the thrust (N) that brings forward speed `v` to `v_target` (m/s)."""
    drag = p["drag_linear"] * v_target + p["drag_quadratic"] * v_target * abs(v_target)
    return clamp(drag + p["speed_gain"] * (v_target - v), -p["max_reverse"], p["max_forward"])


def approach_speed(remaining, cruise, decel):
    """Return the speed (m/s) from which the boat can still stop in `remaining` metres."""
    return min(cruise, math.sqrt(2.0 * decel * max(remaining, 0.0)))


def follow(path, index, x, y, heading, yaw_rate, p):
    """Return (nearest index, engine angle) to follow the path from (x, y) at `heading`."""
    index, (tx, ty) = pursue(path, index, x, y, p["lookahead"])
    error = wrap(math.atan2(ty - y, tx - x) - heading)
    turn = p["heading_gain"] * error - p["yaw_rate_gain"] * yaw_rate
    limit = math.radians(p["max_steer_deg"])
    # A positive engine angle turns the boat to starboard, so the sign flips.
    return index, -clamp(turn, -limit, limit)


def turn_direction(y, yaw):
    """Return +1 (to port) or -1 (to starboard) to turn from `yaw` back to heading 0.

    The shorter way round, unless the bow points nearly backwards: then the way that
    brings the boat back toward the x axis (y = 0), so the race area does not drift away.
    """
    if abs(yaw) < math.radians(150.0):
        return -1 if yaw > 0.0 else 1
    return 1 if y > 0.0 else -1


class Frame:
    """A course frame inside race_map: origin (x, y) and heading `yaw` (rad)."""

    def __init__(self, x, y, yaw):
        """Place the frame."""
        self.x, self.y, self.yaw = x, y, yaw

    def to_course(self, x, y):
        """Return the course position of a race_map position."""
        dx, dy = x - self.x, y - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return c * dx + s * dy, -s * dx + c * dy

    def to_map(self, x, y):
        """Return the race_map position of a course position."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x + c * x - s * y, self.y + s * x + c * y


class Run:
    """One race: its course, the referee, the boat's progress and the result."""

    def __init__(self, name, p):
        """Prepare the race; the course is built when it is placed."""
        self.name, self.title, self.p = name, TITLES[name], p
        self.course = self.frame = self.referee = None
        self.state = UP_NEXT
        self.bearing_deg = 0.0
        self.release_at = self.raced_from = None
        self.path_index = 0
        self.lengths = []
        self.walls = []
        self.touched = set()
        self.walls_touched = False
        self.track = []  # course positions while racing
        self.off_line = None
        self.off_sum = self.off_max = 0.0
        self.off_count = 0
        self.all_gates_at = None  # when the last gate was crossed
        self.stopped_since = None
        self.status = None  # how it ended: "finished", "time limit", "did not dock"
        self.result = None
        self.snapshot = None  # the scoreboard values at the finish
        self.x = self.y = self.heading = 0.0

    @property
    def gates(self):
        """Return the number of gates that are scored."""
        return sum(1 for g in self.course.gates if g.scored) if self.course else 0

    def place(self, x, y, yaw, rng):
        """Build the course at race_map position (x, y), heading `yaw` (rad)."""
        bearing = self.p.get("course_bearing_deg", 0.0)
        if self.name == "sprint":
            span = self.p["bearing_range_deg"]
            bearing = rng.uniform(-span, span)
        self.bearing_deg = bearing
        self.course = build_race(self.name, self.p)
        self.frame = Frame(x, y, yaw + math.radians(bearing))
        ends_on_line = self.course.stop is None and self.course.target is None
        self.referee = Referee(self.course.gates, finish_gate=ends_on_line)
        self.lengths = path_lengths(self.course.path)
        self.walls = wall_points(self.course.walls)

    def remaining(self):
        """Return the distance left along the path (m)."""
        return self.lengths[-1] - self.lengths[self.path_index]

    def locate(self, mx, my, myaw):
        """Store the boat's course position and heading from its race_map pose."""
        self.x, self.y = self.frame.to_course(mx, my)
        self.heading = wrap(myaw - self.frame.yaw)

    def drive(self, yaw_rate, v, now):
        """Return (thrust, engine angle) to race on from the stored position."""
        self.path_index, steer = follow(
            self.course.path, self.path_index, self.x, self.y, self.heading, yaw_rate, self.p
        )
        if self.referee.started and not self.referee.finished:
            # the path is a 0.5 m polyline: the nearest point is close enough to the line
            self.off_line = math.dist(self.course.path[self.path_index], (self.x, self.y))
            self.off_sum += self.off_line
            self.off_count += 1
            self.off_max = max(self.off_max, self.off_line)
        if self.course.stop is None:
            return self.p["thrust"], steer
        remaining = self.remaining()
        if self.referee.index >= len(self.course.gates):
            # past the berth entrance: aim at the stopping point itself
            remaining = min(remaining, math.dist(self.course.stop[:2], (self.x, self.y)))
        target = approach_speed(remaining, self.p["cruise_speed"], self.p["decel"])
        if remaining < 1.0:
            steer = 0.0  # no steering on the spot: it would only swing the stern
        return speed_thrust(target, v, self.p), steer

    def score(self, stamp, v):
        """Score the stored position at time `stamp`; return the gates crossed."""
        crossed = self.referee.update(self.x, self.y, stamp)
        if crossed and self.referee.index >= len(self.course.gates):
            self.all_gates_at = stamp
        p = self.p
        for i, (bx, by, _, radius) in enumerate(self.course.buoys):
            if i not in self.touched and hits_boat(
                self.x,
                self.y,
                self.heading,
                (bx, by),
                radius,
                p["boat_length"],
                p["boat_width"],
            ):
                self.touched.add(i)
        if not self.walls_touched:
            self.walls_touched = any(
                hits_boat(self.x, self.y, self.heading, w, 0.05, p["boat_length"], p["boat_width"])
                for w in self.walls
            )
        if self.state == RACING and (
            not self.track or math.dist(self.track[-1], (self.x, self.y)) > 0.5
        ):
            self.track.append((self.x, self.y))
        self.check_end(stamp, v)
        return crossed

    def check_end(self, stamp, v):
        """End the race when the boat has reached its buoy or docked."""
        if self.referee.finished:
            self.status = self.status or "finished"
            return
        if self.course.target is not None:
            if math.dist(self.course.target, (self.x, self.y)) < self.course.finish_radius:
                self.end(stamp, "finished")
        elif self.course.stop is not None and self.all_gates_at is not None:
            docked = (
                math.dist(self.course.stop[:2], (self.x, self.y)) < self.p["stop_tolerance"]
                and abs(v) < self.p["stop_speed"]
            )
            if not docked:
                self.stopped_since = None
            elif self.stopped_since is None:
                self.stopped_since = stamp
            elif stamp - self.stopped_since >= self.p["stop_hold"]:
                self.end(stamp, "finished")
            if not self.referee.finished and stamp - self.all_gates_at > self.p["give_up"]:
                self.end(stamp, "did not dock")

    def end(self, stamp, status):
        """Stop the clock with the given status."""
        if not self.referee.started and self.raced_from is not None:
            self.referee.start_time = self.raced_from  # never reached the start line
        self.referee.finish(stamp)
        self.status = status

    def next_distance(self):
        """Return the distance to the next gate, or to the berth or buoy after the last one."""
        gate = self.referee.next_gate() if self.referee else None
        if gate is not None:
            return abs(gate.x - self.x)
        if self.course is not None and self.course.target is not None:
            return math.dist(self.course.target, (self.x, self.y))
        if self.course is not None and self.course.stop is not None:
            return math.dist(self.course.stop[:2], (self.x, self.y))
        return 0.0

    def label(self):
        """Return what this race is doing, in a few words."""
        if self.state == FINISHED:
            return "FINISHED" if self.status == "finished" else self.status.upper()
        if self.state != RACING:
            return self.state
        gate = self.referee.next_gate()
        if not self.referee.started:
            return "RACING: to start"
        if gate is not None:
            return f"RACING: next {gate.name}"
        return "RACING: to the buoy" if self.course.target else "RACING: docking"

    def build_result(self, stamp):
        """Return the result as a plain dict."""
        result = {
            "race": self.name,
            "status": self.status,
            "time_s": round(self.referee.elapsed(stamp), 2),
            "gates": self.gates,
            "gates_passed": self.referee.passed,
            "gates_missed": self.referee.missed,
            "buoys_touched": sorted(i + 1 for i in self.touched),
        }
        if self.off_count:
            result["off_line_mean_m"] = round(self.off_sum / self.off_count, 2)
            result["off_line_max_m"] = round(self.off_max, 2)
        if self.course.stop is not None:
            sx, sy, sh = self.course.stop
            result["berth_error_m"] = round(math.dist((sx, sy), (self.x, self.y)), 2)
            result["heading_error_deg"] = round(math.degrees(abs(wrap(self.heading - sh))), 1)
            result["walls_touched"] = self.walls_touched
        if self.course.target is not None:
            result["bearing_deg"] = round(self.bearing_deg, 1)
            result["distance_m"] = self.course.target[0]
        return result


class RaceDay:
    """The races of one day, in order, and the boat's manoeuvres between them."""

    def __init__(self, names, common, races):
        """Prepare the races `names`; `common` and `races[name]` are their parameters."""
        unknown = [n for n in names if n not in RACES]
        if unknown or not names:
            raise ValueError(f"unknown races {unknown}; choose from {', '.join(RACES)}")
        self.p = common
        self.runs = [Run(n, {**common, **races[n]}) for n in names]
        seed = races.get("sprint", {}).get("seed", -1)
        self.rng = random.Random(None if seed is None or seed < 0 else seed)
        self.index = 0
        self.phase = WAITING
        self.phase_since = 0.0
        self.known = False
        self.x = self.y = self.yaw = 0.0
        self.v = 0.0  # forward speed, m/s, negative when going astern
        self.last = None  # (x, y, stamp) the speed is measured from
        self.lead = None  # the lead-out path, in race_map
        self.lead_index = 0
        self.turn_dir = 1
        self.berth = None  # (x, y, distance to back out) after docking, in race_map
        self.placed = []  # races placed since the caller last looked, to put into Gazebo
        self.finished = []  # races finished since the caller last looked
        self.released = False  # True once the boat has been asked to move

    @property
    def current(self):
        """Return the race being run or prepared, or None at the end of the day."""
        return self.runs[self.index] if self.index < len(self.runs) else None

    def on_pose(self, x, y, yaw, stamp):
        """Take the boat centre's race_map pose at time `stamp` (s)."""
        self.x, self.y, self.yaw, self.known = x, y, yaw, True
        if self.last is None:
            self.last = (x, y, stamp)
        elif stamp - self.last[2] >= 0.5:
            x0, y0, t0 = self.last
            vx, vy = (x - x0) / (stamp - t0), (y - y0) / (stamp - t0)
            self.v = vx * math.cos(yaw) + vy * math.sin(yaw)
            self.last = (x, y, stamp)
        run = self.current
        if run is not None and run.frame is not None:
            run.locate(x, y, yaw)
            if run.state == RACING:
                run.score(stamp, self.v)
        return run

    def go(self, phase, now):
        """Switch to another phase at time `now`."""
        self.phase, self.phase_since = phase, now

    def command(self, yaw_rate, now):
        """Return (thrust N, engine angle rad) at time `now`; call it about 10 times a second."""
        p = self.p
        if self.phase == WAITING:
            if self.known:
                self.released = True
                if p["lead_out"] > 0.0:
                    end = (
                        self.x + p["lead_out"] * math.cos(self.yaw),
                        self.y + p["lead_out"] * math.sin(self.yaw),
                    )
                    self.lead, self.lead_index = smooth([(self.x, self.y), end]), 0
                    self.go(LEAD_OUT, now)
                else:
                    self.go(SETTLING, now)
            return 0.0, 0.0
        if self.phase == LEAD_OUT:
            self.lead_index, steer = follow(
                self.lead, self.lead_index, self.x, self.y, self.yaw, yaw_rate, p
            )
            remaining = math.dist(self.lead[-1], (self.x, self.y))
            if remaining < 2.0 and abs(self.v) < 0.3:
                self.go(BRAKING, now)
                return 0.0, 0.0
            target = approach_speed(remaining, p["transit_speed"], p["decel"])
            return speed_thrust(target, self.v, p), steer if remaining > 1.0 else 0.0
        if self.phase == BACKING_OUT:
            # straight astern: the berth is too narrow to turn in
            bx, by, clear = self.berth
            if math.dist((bx, by), (self.x, self.y)) > clear or now - self.phase_since > 40.0:
                self.berth = None
                self.go(BRAKING, now)
                return 0.0, 0.0
            return -p["back_out_thrust"], 0.0
        if self.phase == BRAKING:
            if abs(self.v) < 0.2 and now - self.phase_since > 1.0:
                if self.current is None:
                    self.go(DONE, now)
                elif abs(wrap(self.yaw)) > math.radians(p["turn_from_deg"]):
                    self.turn_dir = turn_direction(self.y, wrap(self.yaw))
                    self.go(TURNING, now)
                else:
                    self.go(SETTLING, now)
            return clamp(-p["brake_gain"] * self.v, -p["brake_thrust"], p["brake_thrust"]), 0.0
        if self.phase == TURNING:
            if (
                abs(wrap(self.yaw)) < math.radians(p["turn_until_deg"])
                or now - self.phase_since > 60
            ):
                self.go(BRAKING, now)
                return 0.0, 0.0
            # turn_dir +1 turns to port (anticlockwise), which needs a negative engine angle
            return p["turn_thrust"], -self.turn_dir * math.radians(p["max_steer_deg"])
        if self.phase == SETTLING:
            if now - self.phase_since >= p["settle_time"]:
                run = self.current
                run.place(self.x, self.y, self.yaw, self.rng)
                run.locate(self.x, self.y, self.yaw)
                run.state, run.release_at = COUNTDOWN, now + run.p["start_delay"]
                self.placed.append(run)
                self.go(RACE, now)
            return 0.0, 0.0
        if self.phase == RACE:
            return self.race(yaw_rate, now)
        return 0.0, 0.0

    def race(self, yaw_rate, now):
        """Run the current race: count down, drive, and move on after the finish."""
        run = self.current
        if run.state == COUNTDOWN:
            if now < run.release_at:
                return 0.0, 0.0
            run.state, run.raced_from = RACING, now
        if not run.referee.finished and now - run.raced_from > run.p["time_limit"]:
            run.end(now, "time limit")
        if run.referee.finished:
            run.state = FINISHED
            run.result = run.build_result(now)
            run.snapshot = self.values(run, now)
            self.finished.append(run)
            self.index += 1
            if run.course.walls:
                # docked bow in at the quay: back out of the berth before anything else
                sx, sy, _ = run.course.stop
                half_length = max(abs(w[0]) for w in run.course.walls)
                self.berth = (*run.frame.to_map(sx, sy), half_length + run.p["back_out_clear"])
                self.go(BACKING_OUT, now)
            else:
                self.go(BRAKING, now)
            return 0.0, 0.0
        return run.drive(yaw_rate, self.v, now)

    def values(self, run, now):
        """Return the scoreboard numbers of one race."""
        if run.snapshot is not None:
            return run.snapshot
        racing = run is self.current and run.state == RACING
        return {
            "elapsed": run.referee.elapsed(now) if run.referee else 0.0,
            "speed_kn": abs(self.v) * 1.943844 if racing else 0.0,
            "heading_deg": (90.0 - math.degrees(self.yaw)) % 360.0,
            "next_gate_m": run.next_distance() if run.course else 0.0,
            "passed": run.referee.passed if run.referee else 0,
            "missed": len(run.referee.missed) if run.referee else 0,
            "touched": len(run.touched),
        }

    def label(self):
        """Return what the boat is doing, for the dashboard."""
        run = self.current
        if self.phase == RACE and run is not None:
            return f"{run.title.upper()} {run.label()}"
        if self.phase == SETTLING and run is not None:
            return f"NEXT: {run.title.upper()}"
        if self.phase == LEAD_OUT:
            return "LEAD-OUT: to the race area"
        if self.phase == BACKING_OUT:
            return "BACKING OUT of the berth"
        if self.phase == BRAKING:
            return "STOPPING" if run is not None else "STOPPING: race day over"
        if self.phase == TURNING:
            return "TURNING back to the race area"
        if self.phase == DONE:
            return "RACE DAY OVER"
        return self.phase

    def results(self):
        """Return every result so far, by race."""
        return {r.name: r.result for r in self.runs if r.result is not None}
