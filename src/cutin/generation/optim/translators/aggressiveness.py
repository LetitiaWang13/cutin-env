"""Resolve aggressiveness levels to TTC and merge-onset targets."""

from cutin.config import RobustnessTargets

# Experimental strict upper limits. The LCT column was fitted on merge onset.
_PROFILES = {
    1: RobustnessTargets(ttc_upper_s=11.2, lct_upper_s=5.2),
    2: RobustnessTargets(ttc_upper_s=8.0, lct_upper_s=4.1),
    3: RobustnessTargets(ttc_upper_s=4.9, lct_upper_s=3.8),
    4: RobustnessTargets(ttc_upper_s=3.0, lct_upper_s=3.4),
    5: RobustnessTargets(ttc_upper_s=2.0, lct_upper_s=2.2),
}


class AggressivenessTranslator:
    def translate(self, aggressiveness: int) -> RobustnessTargets:
        """Return the targets for a configured aggressiveness level."""
        targets = _PROFILES.get(aggressiveness) if type(aggressiveness) is int else None
        if targets is None:
            levels = ", ".join(str(level) for level in sorted(_PROFILES))
            raise ValueError(
                f"Unsupported aggressiveness level {aggressiveness}. "
                f"Available levels: {levels}."
            )
        return targets
