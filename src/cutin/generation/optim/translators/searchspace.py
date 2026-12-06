"""Construct a search space that couples cut-in speed and start position."""

from collections.abc import Iterable
from dataclasses import dataclass, replace
from math import ceil

from cutin.config import RobustnessTargets, SimulationConfig
from cutin.core.scenario import VEHICLE_LENGTH_M, ScenarioConfig

DEFAULT_BOUNDS = ((2.0, 7.0), (2.0, 20.0), (15.0, 40.0), (0.0, 40.0))


@dataclass(frozen=True)
class SearchSpace:
    """Optimizer bounds and the mapping to a concrete scenario."""

    base: ScenarioConfig
    bounds: tuple[tuple[float, float], ...]
    merge_window_s: tuple[float, float] | None = None
    max_offset_m: float = DEFAULT_BOUNDS[3][1]

    def build_scenario(self, parameters: Iterable[float]) -> ScenarioConfig:
        """Use a time fraction in the coupled space, or an explicit physical offset."""
        duration, gap, speed, offset = map(float, parameters)
        base = self.base
        if self.merge_window_s is not None:
            earliest, latest = self.merge_window_s
            closing_speed = base.ego.speed_mps - speed
            bumper_offset = VEHICLE_LENGTH_M + gap
            latest = min(latest, (self.max_offset_m - bumper_offset) / closing_speed)
            onset = earliest + offset * (latest - earliest)
            offset = min(self.max_offset_m, bumper_offset + closing_speed * onset)
        return replace(
            base,
            cutin=replace(base.cutin, x_m=base.ego.x_m + offset, speed_mps=speed),
            cutin_controller=replace(
                base.cutin_controller, target_gap_m=gap, lane_change_duration_s=duration
            ),
        )


class SearchSpaceTranslator:
    def translate(
        self,
        base: ScenarioConfig,
        simulation: SimulationConfig,
        targets: RobustnessTargets,
        bounds: tuple[tuple[float, float], ...] | None = None,
    ) -> SearchSpace:
        """Estimate reachable offsets assuming constant longitudinal speeds.

        The default samples a relative closing speed and a target gap in ranges
        tested on the three-vehicle scene. Its fourth coordinate chooses where to
        reach the target within the estimated merge window. Custom bounds retain
        the original physical offset. Simulation determines actual feasibility.
        """
        if bounds is not None:
            return SearchSpace(base, bounds)

        duration, _, speed, offset = DEFAULT_BOUNDS
        max_offset = min(
            offset[1], base.road.length_m - VEHICLE_LENGTH_M / 2 - base.ego.x_m
        )
        if max_offset <= offset[0]:
            raise ValueError("base scenario has no room for a cut-in ahead of ego")
        fallback = SearchSpace(base, (*DEFAULT_BOUNDS[:3], (offset[0], max_offset)))

        control_hz = simulation.controller_hz
        earliest = ceil(base.cutin_controller.warmup_s * control_hz) / control_hz
        reserve_s = 1 / control_hz
        min_duration = max(duration[0], targets.lct_lower_s - reserve_s)
        max_duration = min(
            duration[1],
            max(duration[0], targets.lct_lower_s) + 1.5,
            base.duration_s - earliest - 2 * reserve_s,
        )
        min_speed = max(speed[0], base.ego.speed_mps - 5.0)
        max_speed = min(speed[1], base.ego.speed_mps - 2.0)
        latest = min(earliest + 4.0, base.duration_s - max_duration - reserve_s)
        max_closing_speed = base.ego.speed_mps - min_speed
        min_gap = 8.0
        max_gap = min(
            14.0, max_offset - VEHICLE_LENGTH_M - max_closing_speed * earliest
        )
        if (
            max_duration <= min_duration
            or max_speed <= min_speed
            or latest <= earliest
            or max_gap <= min_gap
        ):
            return fallback

        coupled: tuple[tuple[float, float], ...] = (
            (min_duration, max_duration),
            (min_gap, max_gap),
            (min_speed, max_speed),
            (0.0, 1.0),
        )
        return SearchSpace(base, coupled, (earliest, latest), max_offset)
