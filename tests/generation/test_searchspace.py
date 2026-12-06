"""Check the linked mapping separately from the simulator and optimizer."""

from dataclasses import replace

import pytest

from cutin.config import RobustnessTargets
from cutin.core.scenario import VEHICLE_LENGTH_M
from cutin.generation.optim.translators.searchspace import (
    DEFAULT_BOUNDS,
    SearchSpaceTranslator,
)
from cutin.interfaces.web.inputs import default_scenario, default_simulation


@pytest.mark.parametrize("warmup_s", [0.0, 2.05])
def test_coupled_endpoints_stay_in_the_merge_window_and_on_the_road(warmup_s):
    base = default_scenario()
    base = replace(
        base, cutin_controller=replace(base.cutin_controller, warmup_s=warmup_s)
    )
    space = SearchSpaceTranslator().translate(
        base, default_simulation(), RobustnessTargets(2.0, 2.2)
    )
    assert space.bounds[0] == pytest.approx((2.1, 3.7))
    assert space.merge_window_s is not None
    earliest, latest = space.merge_window_s
    assert earliest == (0.0 if warmup_s == 0 else 2.1)

    for speed in space.bounds[2]:
        for gap in space.bounds[1]:
            for fraction in (0, 1):
                scene = space.build_scenario((space.bounds[0][0], gap, speed, fraction))
                offset = scene.cutin.x_m - scene.ego.x_m
                closing = base.ego.speed_mps - speed
                onset = (offset - VEHICLE_LENGTH_M - gap) / closing
                assert earliest - 1e-9 <= onset <= latest + 1e-9
                assert offset <= DEFAULT_BOUNDS[3][1]
                assert scene.cutin.speed_mps == speed
                assert scene.cutin_controller.target_gap_m == gap
                assert scene.ego == base.ego and scene.front == base.front


def test_zero_lct_floor_keeps_the_coupled_search_space():
    space = SearchSpaceTranslator().translate(
        default_scenario(), default_simulation(), RobustnessTargets(0.0, 0.0)
    )
    assert space.bounds[0] == pytest.approx((2.0, 3.5))
    assert space.merge_window_s is not None


def test_custom_bounds_keep_the_fourth_parameter_as_a_physical_offset():
    base = default_scenario()
    bounds = ((2, 2.5), (8, 14), (20, 23), (14, 24))
    space = SearchSpaceTranslator().translate(
        base, default_simulation(), RobustnessTargets(2.0, 2.2), bounds=bounds
    )
    assert space.bounds == bounds
    assert space.build_scenario((2.1, 10, 21, 18)).cutin.x_m == base.ego.x_m + 18


def test_default_falls_back_when_no_closing_speed_fits_the_speed_range():
    base = default_scenario()
    base = replace(base, ego=replace(base.ego, speed_mps=10))
    space = SearchSpaceTranslator().translate(
        base, default_simulation(), RobustnessTargets(2.0, 2.2)
    )
    assert space.bounds == DEFAULT_BOUNDS
    assert space.merge_window_s is None
