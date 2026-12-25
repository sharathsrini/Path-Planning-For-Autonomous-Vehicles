"""The README, the saved numbers and the script have to agree."""
import json
import math
import re

import pytest
from scipy.stats import binomtest

import limits
from Sharath.tow_train import Train, plan
from Sharath.tow_train.worlds import corner

SAVED = json.loads(limits.SAVED.read_text())
README = limits.README.read_text()


def test_readme_shows_exactly_what_the_script_prints():
    assert limits.readme_block(README) == limits.render(SAVED).strip()


def test_a_changed_number_is_noticed():
    edited = json.loads(json.dumps(SAVED))
    edited["3"]["floors"][-1]["found"] -= 20
    assert limits.readme_block(README) != limits.render(edited).strip()
    assert limits.differences(SAVED, edited)
    assert not limits.differences(SAVED, SAVED)


def test_a_changed_corner_width_is_noticed():
    """Corner widths get no slack: 5 cm is a whole step of the table."""
    for key in ("from", "narrowest", "fine"):
        edited = json.loads(json.dumps(SAVED))
        edited["4"]["corner"][key] += 0.05
        assert limits.differences(SAVED, edited), key
    edited = json.loads(json.dumps(SAVED))
    edited["4"]["corner"]["gaps"][0] += 0.05
    assert limits.differences(SAVED, edited)


def test_every_width_has_200_runs():
    for n in limits.COUNTS:
        for row in SAVED[str(n)]["floors"]:
            assert row["runs"] == 200 == row["found"] + row["no_route"] + row["gave_up"]


@pytest.mark.parametrize("count,width", [(1, 1.8), (1, 2.0), (2, 2.4), (3, 2.8), (4, 3.4), (5, 3.6)])
def test_fresh_runs_match_the_saved_floors(count, width):
    """Runs a real sample again. GitHub Actions runs all of it with --check."""
    limits.floor_job((1, 3.0, 0))
    seeds = range(200) if count == 1 else range(40)
    found = sum(limits.floor_job((count, width, s))[1] == "found" for s in seeds)
    row = next(r for r in SAVED[str(count)]["floors"] if r["width"] == width)
    if len(seeds) == 200:
        assert abs(found - row["found"]) <= 2
    else:
        misses = row["runs"] - row["found"]
        assert len(seeds) - found <= misses + 2


@pytest.mark.parametrize("count", limits.COUNTS)
def test_fresh_corners_match_the_saved_corners(count):
    c = SAVED[str(count)]["corner"]
    train = Train.standard(count)
    assert plan(train, corner(train, c["from"])).found
    assert plan(train, corner(train, c["narrowest"])).found
    assert not plan(train, corner(train, c["narrowest"] - 0.05)).found
    for w in c["gaps"]:
        assert not plan(train, corner(train, w)).found


def test_interval_matches_scipy():
    for k, n in ((0, 200), (3, 200), (100, 200), (197, 200), (200, 200)):
        ci = binomtest(k, n).proportion_ci(method="wilson")
        assert limits.interval(k, n) == (round(100 * ci.low), round(100 * ci.high))
