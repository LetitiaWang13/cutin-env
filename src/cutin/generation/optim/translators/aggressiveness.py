"""Map measured TTC and actual LCT onto exclusive aggressiveness levels.

The TTC edges are the previous fixed upper limits, split so a value belongs to
one level. The LCT edges bound observed duration (completion minus onset). They
are provisional placeholders: the old LCT column was fitted on merge onset and
is not reused here. Replace this table after a duration calibration.

On each axis the band midpoint maps to the integer level. That integer is the
representative target inside the level. A trajectory's measured level uses only
its own TTC and LCT, never the level the user asked to search for.
"""

from dataclasses import dataclass
from math import isfinite

from cutin.config import RobustnessTargets

# level, inclusive lower, exclusive upper. A lower of 0 is exclusive too.
_TTC_BANDS = (
    (1, 8.0, 11.2),
    (2, 4.9, 8.0),
    (3, 3.0, 4.9),
    (4, 2.0, 3.0),
    (5, 0.0, 2.0),
)
# Provisional observed-duration bands, in seconds. Not an onset fit.
_LCT_BANDS = (
    (1, 4.4, 5.2),
    (2, 3.8, 4.4),
    (3, 3.2, 3.8),
    (4, 2.6, 3.2),
    (5, 2.0, 2.6),
)
_LEVELS = {level for level, _, _ in _TTC_BANDS}


@dataclass(frozen=True)
class AggressivenessLevel:
    """One exclusive level and the upper limits used by signed robustness."""

    level: int
    ttc_lower_s: float
    ttc_upper_s: float
    lct_lower_s: float
    lct_upper_s: float

    @property
    def targets(self) -> RobustnessTargets:
        return RobustnessTargets(self.ttc_upper_s, self.lct_upper_s)


LEVELS: tuple[AggressivenessLevel, ...] = tuple(
    AggressivenessLevel(level, ttc_lo, ttc_hi, lct_lo, lct_hi)
    for (level, ttc_lo, ttc_hi), (_, lct_lo, lct_hi) in zip(
        _TTC_BANDS, _LCT_BANDS, strict=True
    )
)
_BY_LEVEL = {level.level: level for level in LEVELS}


def require_level(aggressiveness: int) -> int:
    """Return a supported level, or raise with the available levels listed."""
    if type(aggressiveness) is int and aggressiveness in _BY_LEVEL:
        return aggressiveness
    available = ", ".join(str(level) for level in sorted(_BY_LEVEL))
    raise ValueError(
        f"Unsupported aggressiveness level {aggressiveness}. "
        f"Available levels: {available}."
    )


def _inside(value: float, lower: float, upper: float) -> bool:
    if lower == 0:
        return 0 < value < upper
    return lower <= value < upper


def _band(value: float, bands: tuple[tuple[int, float, float], ...]) -> int | None:
    if isinstance(value, bool) or not isinstance(value, int | float):
        return None
    if not isfinite(value) or value <= 0:
        return None
    for level, lower, upper in bands:
        if _inside(value, lower, upper):
            return level
    return None


def _position(
    value: float, bands: tuple[tuple[int, float, float], ...]
) -> float | None:
    """Place one measurement on the 1–5 axis. Band midpoints land on integers.

    Outside the outer edges the end band's slope continues, so a too-mild or
    too-fast maneuver still produces a finite distance. Missing measurements do not.
    """
    if isinstance(value, bool) or not isinstance(value, int | float):
        return None
    if not isfinite(value) or value <= 0:
        return None
    mild_level, mild_lower, mild_upper = bands[0]
    sharp_level, sharp_lower, sharp_upper = bands[-1]
    if value >= mild_upper:
        width = mild_upper - mild_lower
        return (mild_level - 0.5) - (value - mild_upper) / width
    if sharp_lower > 0 and value < sharp_lower:
        width = sharp_upper - sharp_lower
        return (sharp_level + 0.5) - (value - sharp_lower) / width
    for level, lower, upper in bands:
        if _inside(value, lower, upper):
            width = upper - lower
            return (level + 0.5) - (value - lower) / width
    return None


def measured_level(ttc_s: float | None, lct_s: float | None) -> int | None:
    """Return the one level that contains both measurements, if they agree.

    Conflicting axes and values outside every band are unclassified. The result
    does not depend on a requested search level.
    """
    ttc_level = None if ttc_s is None else _band(ttc_s, _TTC_BANDS)
    lct_level = None if lct_s is None else _band(lct_s, _LCT_BANDS)
    if ttc_level is None or ttc_level != lct_level:
        return None
    return ttc_level


def matching_loss(
    ttc_s: float | None, lct_s: float | None, target_level: int
) -> float | None:
    """Equal-weight distance from both axes to the target level's midpoint.

    This is the provisional search objective, not the signed robustness score
    and not its absolute value. Missing TTC or LCT returns None rather than 0.
    """
    target = require_level(target_level)
    ttc_position = None if ttc_s is None else _position(ttc_s, _TTC_BANDS)
    lct_position = None if lct_s is None else _position(lct_s, _LCT_BANDS)
    if ttc_position is None or lct_position is None:
        return None
    return (ttc_position - target) ** 2 + (lct_position - target) ** 2


class AggressivenessTranslator:
    def translate(self, aggressiveness: int) -> RobustnessTargets:
        """Return the upper limits whose violation the robustness score reports."""
        return _BY_LEVEL[require_level(aggressiveness)].targets
