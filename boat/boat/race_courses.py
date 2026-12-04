"""The AI Class race courses: slalom, figure of 8, docking and sprint. Plain Python, no ROS.

Each builder returns a Course (see slalom_course.py) in its own course frame: metres,
origin at the boat's centre when the course is placed, x ahead, y to port.

The 2027 courses are not published. These follow the 2025 and 2026 MEBC descriptions,
and every size is a parameter in boat/config/race_day.yaml. Buoy sizes are estimated from
our own MEBC 2026 photos, not measured.
"""

import math

from boat.slalom_course import Course, Gate, build_course, smooth

WHITE, GREEN = (0.95, 0.95, 0.95), (0.1, 0.75, 0.25)
ORANGE, GREY = (1.0, 0.5, 0.05), (0.55, 0.55, 0.6)

# role: (height in m, colour). Radii come from the course, because they are parameters.
BUOY_LOOKS = {
    "pylon": (1.3, WHITE),  # slalom pylon, 0.7 m diameter
    "end": (1.3, GREEN),  # the slalom's last buoy, rounded
    "mark": (1.3, ORANGE),  # figure of 8 and docking turn marks
    "entry": (0.6, ORANGE),  # docking entry floats, 0.5 m
    "target": (1.1, GREEN),  # sprint: green ring marker, 2.2 m
}
WALL_HEIGHT = 0.6  # m above the water, a pontoon
WALL_THICKNESS = 0.4  # m

RACES = ("slalom", "figure8", "docking", "sprint")
TITLES = {
    "slalom": "Slalom",
    "figure8": "Figure of 8",
    "docking": "Docking",
    "sprint": "Sprint",
}


def build_slalom(buoy_count, buoy_spacing, first_buoy, start_line, clearance, buoy_radius):
    """Build the slalom of the 2025 MEBC AI Slalom: weave out, round the end buoy, weave back."""
    return build_course(
        buoy_count, buoy_spacing, first_buoy, start_line, clearance, radius=buoy_radius
    )


def build_figure8(first_mark, mark_distance, start_line, loop_radius, mark_radius):
    """Build a figure of 8 around two marks on the x axis.

    The boat passes mark A on port, crosses to round mark B anticlockwise, crosses back
    to round mark A clockwise, and finishes passing mark A on port again: one full eight.
    """
    a, b = first_mark, first_mark + mark_distance
    mid, r = (a + b) / 2.0, loop_radius
    if not 0.0 < start_line < a - r:
        raise ValueError("the start line must lie between the boat and the loop around mark A")
    if not 0.0 < r < mark_distance / 3.0:
        raise ValueError("the loop radius must be positive and under a third of the distance")

    buoys = [(a, 0.0, "mark", mark_radius), (b, 0.0, "mark", mark_radius)]
    gates = [
        Gate("start", start_line, 1, 0),
        Gate("mark A", a, 1, 1),
        Gate("mark B in", b, 1, -1),
        Gate("mark B out", b, -1, 1),
        Gate("mark A back", a, -1, -1),
        Gate("finish", a, 1, 0),
    ]
    points = [(0.0, 0.0), (start_line, 0.0), (a, r), (mid, 0.0)]
    points += [(b, -r), (b + r, 0.0), (b, r), (mid, 0.0)]
    points += [(a, -r), (a - r, 0.0), (a, r), (a + 6.0, r)]
    return Course(buoys, gates, smooth(points))


def build_docking(
    entry_distance,
    entry_half_width,
    turn_mark,
    clearance,
    berth_length,
    berth_width,
    mark_radius,
    entry_radius,
):
    """Build a docking run: leave the berth, round a mark, come back and stop in the berth.

    The boat starts at rest in the middle of the berth, bow out. The berth is open ahead
    (+x), with a quay behind and a pontoon on each side. It leaves through the pair of
    entry buoys, rounds the turn mark clockwise, comes back through the entry buoys
    and stops bow in, where it started.
    """
    half_l, half_w = berth_length / 2.0, berth_width / 2.0
    if entry_distance < half_l + 4.0:
        raise ValueError("the entry buoys must be at least 4 m outside the berth")
    if turn_mark < entry_distance + 3.0 * clearance:
        raise ValueError("the turn mark is too close to the entry buoys")
    if clearance <= 0.0:
        raise ValueError("clearance must be positive")

    buoys = [
        (entry_distance, entry_half_width, "entry", entry_radius),
        (entry_distance, -entry_half_width, "entry", entry_radius),
        (turn_mark, 0.0, "mark", mark_radius),
    ]
    walls = (
        (-half_l, -half_w, -half_l, half_w),  # the quay, behind the stern
        (-half_l, half_w, half_l, half_w),  # port pontoon
        (-half_l, -half_w, half_l, -half_w),  # starboard pontoon
    )
    inside = entry_half_width - entry_radius
    gates = [
        Gate("start", 1.0, 1, 0),
        Gate("entry out", entry_distance, 1, 0, between=inside),
        Gate("mark out", turn_mark, 1, 1),
        Gate("mark back", turn_mark, -1, -1),
        Gate("entry back", entry_distance, -1, 0, between=inside),
        Gate("berth", half_l, -1, 0, between=half_w),
    ]
    c = clearance
    points = [(0.0, 0.0), (entry_distance, 0.0), (turn_mark, c), (turn_mark + c, 0.0)]
    points += [(turn_mark, -c), (entry_distance, 0.0), (half_l + 3.0, 0.0), (0.0, 0.0)]
    return Course(buoys, gates, smooth(points), walls=walls, stop=(0.0, 0.0, math.pi))


def build_sprint(distance, start_line, finish_radius, target_radius):
    """Build the sprint: a dash to one green buoy `distance` ahead (the bearing is the frame's)."""
    if not 0.0 < start_line < distance - 2.0 * finish_radius:
        raise ValueError("the buoy must lie well beyond the start line")
    buoys = [(distance, 0.0, "target", target_radius)]
    gates = [Gate("start", start_line, 1, 0)]
    # Aim just short of the buoy: the race ends inside finish_radius, before any touch.
    points = [(0.0, 0.0), (start_line, 0.0), (distance - target_radius - 2.0, 0.0)]
    return Course(
        buoys,
        gates,
        smooth(points),
        target=(distance, 0.0),
        finish_radius=finish_radius,
    )


BUILDERS = {
    "slalom": build_slalom,
    "figure8": build_figure8,
    "docking": build_docking,
    "sprint": build_sprint,
}


def build_race(name, params):
    """Build race `name` from its parameters (only the ones its builder takes are used)."""
    builder = BUILDERS[name]
    names = builder.__code__.co_varnames[: builder.__code__.co_argcount]
    return builder(**{n: params[n] for n in names})


def path_lengths(path):
    """Return the distance along the path from its start to each point."""
    total, lengths = 0.0, [0.0]
    for p, q in zip(path, path[1:], strict=False):
        total += math.dist(p, q)
        lengths.append(total)
    return lengths


def wall_points(walls, step=0.25):
    """Return points every `step` metres along the walls, for touch checks."""
    points = []
    for x0, y0, x1, y1 in walls:
        n = max(1, round(math.hypot(x1 - x0, y1 - y0) / step))
        points += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n + 1)]
    return points
