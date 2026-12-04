"""Tests for the race scoreboard picture."""

from io import BytesIO

import pytest
from PIL import Image

from boat.scoreboard import BAD, GOOD, SIZE, cells, draw_scoreboard, draw_summary

VALUES = {
    "elapsed": 93.4,
    "speed_kn": 4.6,
    "next_gate_m": 12.0,
    "passed": 10,
    "missed": 0,
    "touched": 0,
}


@pytest.mark.parametrize(
    "state", ["WAITING", "RACING: next buoy 4 back", "STOPPED: no GPS or IMU"]
)
def test_draws_every_state(state):
    """Every state gives a readable JPEG of the right size."""
    image = Image.open(BytesIO(draw_scoreboard(state, VALUES, 10)))
    assert image.size == SIZE


def test_misses_and_touches_turn_red():
    """Mistakes stand out, a clean run is green."""
    clean = {c[0]: c for c in cells("FINISHED", VALUES, 10)}
    assert clean["MISSED"][2] == clean["TOUCHED"][2] == clean["STATE"][2] == GOOD
    bad = {c[0]: c for c in cells("FINISHED", {**VALUES, "missed": 1, "touched": 2}, 10)}
    assert bad["MISSED"][2] == bad["TOUCHED"][2] == BAD
    assert bad["GATES"][1] == "10 / 10"


def test_sprint_has_no_gate_cells_and_extras_come_last():
    """Without gates the gate cells go; a race's own figures are added at the end."""
    row = cells("RACING: to the buoy", VALUES, 0, [("BEARING", "+12°", None)])
    labels = [c[0] for c in row]
    assert "GATES" not in labels and "MISSED" not in labels
    assert labels[-1] == "BEARING"


def test_failures_are_red():
    """A race stopped by its time limit stands out."""
    assert cells("TIME LIMIT", VALUES, 10)[0][2] == BAD


def test_summary_grows_with_the_races():
    """The race day table has one row per race."""
    rows = [("Slalom", "FINISHED", "93.4 s", "10 / 10", 0, "")] * 4
    one = Image.open(BytesIO(draw_summary("RACE DAY", rows[:1])))
    four = Image.open(BytesIO(draw_summary("RACE DAY", rows)))
    assert four.size[0] == one.size[0] == SIZE[0]
    assert four.size[1] > one.size[1]
