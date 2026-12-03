"""Observed lane-change onset and duration."""

from dataclasses import dataclass
from math import isfinite
from typing import Literal

from cutin.core.record import ScenarioRecord


@dataclass(frozen=True)
class LaneChangeMeasurement:
    """LCT is the start time relative to the beginning of the episode."""

    start_time_s: float | None
    duration_s: float | None
    unavailable_reason: (
        Literal[
            "merge_not_started",
            "invalid_merge_start_time",
        ]
        | None
    ) = None


def observe(record: ScenarioRecord) -> LaneChangeMeasurement:
    """Measure onset and include duration when a valid completion is recorded."""
    start = record.merge_start_time_s
    completion = record.merge_completion_time_s
    if start is None and completion is None:
        return LaneChangeMeasurement(None, None, "merge_not_started")
    if start is None or not isfinite(start) or start < 0:
        return LaneChangeMeasurement(None, None, "invalid_merge_start_time")
    if completion is None or not isfinite(completion) or completion <= start:
        return LaneChangeMeasurement(start, None)
    return LaneChangeMeasurement(start, completion - start)


def compute(record: ScenarioRecord) -> float | None:
    """Return elapsed time from simulation start to the observed merge start."""
    return observe(record).start_time_s
