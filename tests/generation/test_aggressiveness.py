"""TTC bands and measured target compliance."""

import pytest

from cutin.config import GenerationConfig, RobustnessTargets
from cutin.generation.optim.translators.aggressiveness import (
    AggressivenessTranslator,
    measured_level,
)


@pytest.mark.parametrize(
    ("level", "ttc", "lct"),
    [(1, 8.0, 3.7), (2, 4.9, 3.4), (3, 3.0, 3.1), (4, 2.0, 2.8), (5, 0.0, 0.0)],
)
def test_aggressiveness_profiles_keep_the_requested_limits(level, ttc, lct):
    assert AggressivenessTranslator().translate(level) == RobustnessTargets(ttc, lct)


def test_default_aggressiveness_is_level_five():
    assert GenerationConfig().aggressiveness == 5


@pytest.mark.parametrize(
    ("ttc", "lct", "level"),
    [
        (0.0, 2.3, None),
        (0.1, 0.1, 5),
        (1.9, 1.9, 5),
        (1.9, 0.0, None),
        (2.0, 2.79, None),
        (2.0, 2.8, 4),
        (3.0, 3.1, 3),
        (4.9, 3.4, 2),
        (8.0, 3.7, 1),
        (11.21, 2.0, None),
        (11.21, 5.21, 1),
        (None, 2.0, None),
        (2.1, None, None),
    ],
)
def test_measured_level_uses_ttc_band_and_applies_its_lct_limit(ttc, lct, level):
    assert measured_level(ttc, lct) == level


@pytest.mark.parametrize("level", [-1, 6, True, 5.0])
def test_unsupported_aggressiveness_reports_available_levels(level):
    with pytest.raises(ValueError, match=r"Available levels: 1, 2, 3, 4, 5\."):
        AggressivenessTranslator().translate(level)
