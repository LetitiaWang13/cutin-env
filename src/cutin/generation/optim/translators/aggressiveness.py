"""Map aggressiveness levels to TTC bands and lane-change duration limits."""

from math import isfinite

from cutin.config import RobustnessTargets

_PROFILES = {
    1: RobustnessTargets(ttc_lower_s=8.0, lct_lower_s=3.7),
    2: RobustnessTargets(ttc_lower_s=4.9, lct_lower_s=3.4),
    3: RobustnessTargets(ttc_lower_s=3.0, lct_lower_s=3.1),
    4: RobustnessTargets(ttc_lower_s=2.0, lct_lower_s=2.8),
    5: RobustnessTargets(ttc_lower_s=0.0, lct_lower_s=0.0),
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
    """Return the TTC band if the observed duration meets that band's floor."""
    if ttc_s is None or lct_s is None:
        return None
    if not (isfinite(ttc_s) and isfinite(lct_s) and ttc_s > 0 and lct_s > 0):
        return None
    for level, targets in _PROFILES.items():
        if ttc_s >= targets.ttc_lower_s:
            return level if lct_s >= targets.lct_lower_s else None
    return None


class AggressivenessTranslator:
    def translate(self, aggressiveness: int) -> RobustnessTargets:
        """Resolve the TTC and LCT floors for the target level."""
        return _PROFILES[require_level(aggressiveness)]
