"""Nested aggressiveness profiles and measured target compliance."""

import pytest

from cutin.config import GenerationConfig, RobustnessTargets
from cutin.generation.optim.translators.aggressiveness import (
    AggressivenessTranslator,
    measured_level,
)


@pytest.mark.parametrize(
    ("level", "ttc", "lct"),
    [(1, 11.2, 5.2), (2, 8.0, 4.1), (3, 4.9, 3.8), (4, 3.0, 3.4), (5, 2.0, 2.2)],
)
def test_aggressiveness_profiles_keep_the_requested_limits(level, ttc, lct):
    assert AggressivenessTranslator().translate(level) == RobustnessTargets(ttc, lct)


def test_default_aggressiveness_is_level_five():
    assert GenerationConfig().aggressiveness == 5


@pytest.mark.parametrize(
    ("ttc", "lct", "level"),
    [
        (1.0, 1.9, 5),
        (1.0, 0.0, None),
        (1.0, 2.2, 5),
        (2.0, 2.0, 5),
        (1.0, 4.4, 1),
        (11.2, 2.0, 1),
        (1.0, 5.2, 1),
        (11.21, 2.0, None),
        (1.0, 5.21, None),
        (None, 2.0, None),
        (1.0, None, None),
    ],
)
def test_measured_level_is_the_highest_level_meeting_both_limits(ttc, lct, level):
    assert measured_level(ttc, lct) == level


@pytest.mark.parametrize("level", [-1, 6, True, 5.0])
def test_unsupported_aggressiveness_reports_available_levels(level):
    with pytest.raises(ValueError, match=r"Available levels: 1, 2, 3, 4, 5\."):
        AggressivenessTranslator().translate(level)
