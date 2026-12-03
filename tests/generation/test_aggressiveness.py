"""Exclusive aggressiveness bands and the provisional matching loss."""

import pytest

from cutin.config import GenerationConfig, RobustnessTargets
from cutin.generation.optim.translators.aggressiveness import (
    LEVELS,
    AggressivenessTranslator,
    matching_loss,
    measured_level,
)


def test_default_aggressiveness_resolves_to_level_five_targets():
    translator = AggressivenessTranslator()

    targets = translator.translate(GenerationConfig().aggressiveness)

    assert isinstance(targets, RobustnessTargets)
    assert targets == translator.translate(5)
    assert targets == LEVELS[4].targets


def test_higher_aggressiveness_levels_have_stricter_targets():
    translator = AggressivenessTranslator()
    profiles = [translator.translate(level) for level in range(1, 6)]

    for lower, higher in zip(profiles[:-1], profiles[1:], strict=True):
        assert higher.ttc_upper_s < lower.ttc_upper_s
        assert higher.lct_upper_s < lower.lct_upper_s


def test_band_edges_belong_to_exactly_one_level():
    assert measured_level(2.0, 2.6) == 4
    assert measured_level(1.999, 2.599) == 5
    assert measured_level(8.0, 4.4) == 1
    assert measured_level(11.2, 4.4) is None
    assert measured_level(1.0, 4.4) is None  # Axes disagree.


def test_measured_level_ignores_the_requested_target():
    mild_ttc, mild_lct = 9.0, 4.8
    sharp_ttc, sharp_lct = 1.0, 2.2

    assert measured_level(mild_ttc, mild_lct) == 1
    assert measured_level(sharp_ttc, sharp_lct) == 5
    for target in range(1, 6):
        assert measured_level(sharp_ttc, sharp_lct) == 5
        assert matching_loss(sharp_ttc, sharp_lct, target) != matching_loss(
            mild_ttc, mild_lct, target
        )


def test_matching_loss_is_zero_at_a_level_midpoint_and_missing_metrics_stay_none():
    ttc_mid = (LEVELS[2].ttc_lower_s + LEVELS[2].ttc_upper_s) / 2
    lct_mid = (LEVELS[2].lct_lower_s + LEVELS[2].lct_upper_s) / 2

    assert measured_level(ttc_mid, lct_mid) == 3
    assert matching_loss(ttc_mid, lct_mid, 3) == pytest.approx(0.0)
    assert matching_loss(ttc_mid, lct_mid, 5) == pytest.approx(8.0)
    assert matching_loss(None, lct_mid, 3) is None
    assert matching_loss(ttc_mid, None, 3) is None
    assert matching_loss(0.0, lct_mid, 3) is None


@pytest.mark.parametrize("level", [-1, 6, True, 5.0])
def test_unsupported_aggressiveness_reports_available_levels(level):
    with pytest.raises(ValueError, match=r"Available levels: 1, 2, 3, 4, 5\."):
        AggressivenessTranslator().translate(level)
    with pytest.raises(ValueError, match=r"Available levels: 1, 2, 3, 4, 5\."):
        matching_loss(3.5, 3.5, level)
