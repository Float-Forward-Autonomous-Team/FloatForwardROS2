"""Tests for the figure of 8, docking and sprint courses."""

import math

import pytest

from boat.race_courses import build_race, path_lengths, wall_points
from boat.race_logic import DEFAULTS
from boat.slalom_course import Referee, hits_boat


def run(course, points, finish_gate=True, dt=0.1):
    """Feed the points to a referee, one every dt seconds."""
    referee = Referee(course.gates, finish_gate=finish_gate)
    for i, (x, y) in enumerate(points):
        referee.update(x, y, i * dt)
    return referee


@pytest.mark.parametrize("name", ["slalom", "figure8", "docking", "sprint"])
def test_every_course_path_clears_its_buoys(name):
    """Following the path never brings the boat's centre near a buoy."""
    course = build_race(name, DEFAULTS[name])
    for x, y, _, radius in course.buoys:
        if course.target == (x, y):
            continue  # the sprint path ends short of its buoy, on purpose
        assert min(math.dist(p, (x, y)) for p in course.path) > radius + 2.5


def test_figure8_path_is_a_clean_run():
    """The figure of 8 path passes every mark on the right side and finishes."""
    course = build_race("figure8", DEFAULTS["figure8"])
    referee = run(course, course.path)
    assert referee.finished
    assert referee.missed == []
    assert referee.passed == 4


def test_figure8_round_one_mark_only_does_not_finish():
    """A loop around mark B alone and straight back is not a figure of 8."""
    course = build_race("figure8", DEFAULTS["figure8"])
    half = course.path[: len(course.path) // 2]
    assert not run(course, half + half[::-1]).finished


def test_docking_path_passes_every_gate_and_ends_in_the_berth():
    """The docking path goes out through the entry, round the mark, back and into the berth."""
    course = build_race("docking", DEFAULTS["docking"])
    referee = run(course, course.path, finish_gate=False)
    assert not referee.finished  # docking ends by stopping, not on a line
    assert referee.index == len(course.gates)
    assert referee.missed == []
    assert referee.passed == 5
    assert course.path[-1] == pytest.approx(course.stop[:2])


def test_docking_starts_and_ends_clear_of_the_berth_walls():
    """The boat fits in the berth at its start and stopping point."""
    p = DEFAULTS["docking"]
    course = build_race("docking", p)
    walls = wall_points(course.walls)
    for heading in (0.0, math.pi):
        assert not any(hits_boat(0.0, 0.0, heading, w, 0.05, 4.9, 2.4) for w in walls)


def test_docking_outside_the_entry_buoys_is_missed():
    """Coming back wide of the entry buoys misses the entry gate."""
    course = build_race("docking", DEFAULTS["docking"])
    wide = [(x, y - 6.0 if x > 6.0 else y) for x, y in course.path]
    referee = run(course, wide, finish_gate=False)
    assert "entry back" in referee.missed


def test_sprint_ends_at_the_buoy():
    """The sprint has a start line, then a buoy to reach."""
    p = DEFAULTS["sprint"]
    course = build_race("sprint", p)
    assert course.target == (p["distance"], 0.0)
    assert math.dist(course.path[-1], course.target) < course.finish_radius
    assert [g.name for g in course.gates] == ["start"]


@pytest.mark.parametrize(
    "name,bad",
    [
        ("figure8", {"loop_radius": 20.0}),
        ("figure8", {"start_line": 20.0}),
        ("docking", {"entry_distance": 5.0}),
        ("docking", {"turn_mark": 20.0}),
        ("sprint", {"distance": 10.0}),
    ],
)
def test_impossible_courses_are_refused(name, bad):
    """A course that cannot be driven is an error."""
    with pytest.raises(ValueError):
        build_race(name, {**DEFAULTS[name], **bad})


def test_path_lengths():
    """Lengths add up along the path."""
    assert path_lengths([(0, 0), (3, 4), (3, 6)]) == [0.0, 5.0, 7.0]
