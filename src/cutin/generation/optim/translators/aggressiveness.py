"""Map aggressiveness targets to nested TTC and lane-change duration limits."""

from math import isfinite

from cutin.config import RobustnessTargets

_PROFILES = {
    1: RobustnessTargets(ttc_upper_s=11.2, lct_upper_s=5.2),
    2: RobustnessTargets(ttc_upper_s=8.0, lct_upper_s=4.1),
    3: RobustnessTargets(ttc_upper_s=4.9, lct_upper_s=3.8),
    4: RobustnessTargets(ttc_upper_s=3.0, lct_upper_s=3.4),
    5: RobustnessTargets(ttc_upper_s=2.0, lct_upper_s=2.2),
}
LEVELS = tuple(_PROFILES)


def require_level(aggressiveness: int) -> int:
    """Return a supported level, or raise with the available levels listed."""
    if type(aggressiveness) is int and aggressiveness in _PROFILES:
        return aggressiveness
    available = ", ".join(map(str, LEVELS))
    raise ValueError(
        f"Unsupported aggressiveness level {aggressiveness}. "
        f"Available levels: {available}."
    )


def measured_level(ttc_s: float | None, lct_s: float | None) -> int | None:
    """Return the highest level whose two upper limits the run meets."""
    if ttc_s is None or lct_s is None:
        return None
    if not (isfinite(ttc_s) and isfinite(lct_s) and ttc_s > 0 and lct_s > 0):
        return None
    for level in reversed(LEVELS):
        targets = _PROFILES[level]
        if ttc_s <= targets.ttc_upper_s and lct_s <= targets.lct_upper_s:
            return level
    return None


class AggressivenessTranslator:
    def translate(self, aggressiveness: int) -> RobustnessTargets:
        """Resolve the inclusive upper limits for the configured target level."""
        return _PROFILES[require_level(aggressiveness)]
