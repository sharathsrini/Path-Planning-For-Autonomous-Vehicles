"""The planner numbers in the README, the saved file and the script have to agree."""
import json

import planners

SAVED = json.loads(planners.SAVED.read_text())


def test_readme_shows_exactly_what_the_script_prints():
    page = planners.README.read_text(encoding="utf-8")
    shown = page.split(planners.MARKS[0])[1].split(planners.MARKS[1])[0]
    assert shown.strip() == planners.render(SAVED).strip()


def test_the_first_maps_give_the_saved_answers_again():
    """Times differ between machines. Routes should not."""
    again = planners.maps(4, planners.PLANNERS)
    for name, runs in again.items():
        for new, old in zip(runs, SAVED["maps"][name]):
            assert (new[0] is None) == (old[0] is None), name
            assert new[0] is None or abs(new[0] - old[0]) < 0.01 * old[0], name
    assert planners.pursuit() == SAVED["pursuit"]


def test_none_of_the_measured_routes_touches():
    """The README says so, so look: the first yards again, with polygons from shapely."""
    from pathplanning import HybridAStar
    from test_pathplanning import touches

    for seed in range(12):
        world = planners.random_map(seed)
        route = HybridAStar(headings=24).plan(planners.CAR, world, planners.START, planners.GOAL)
        assert not touches(planners.CAR, world, route.poses(0.02)), seed


def test_every_table_has_200_maps():
    assert {len(runs) for runs in SAVED["maps"].values()} == {200}
