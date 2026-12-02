"""Observed lane-change onset and the actual lane-change time."""

from dataclasses import dataclass
from math import isfinite
from typing import Literal

from cutin.core.record import ScenarioRecord


@dataclass(frozen=True)
class LaneChangeMeasurement:
    """Onset is kept for the record. Only `duration_s` is the actual LCT."""

    start_time_s: float | None
    duration_s: float | None
    unavailable_reason: (
        Literal[
            "merge_not_started",
            "invalid_merge_start_time",
            "merge_not_completed",
        ]
        | None
    ) = None


def observe(record: ScenarioRecord) -> LaneChangeMeasurement:
    """Measure onset from episode zero and LCT as completion minus onset.

    A maneuver that never finishes has LCT `None` and a reason. The missing
    duration is not replaced with zero or with the onset time.
    """
    start = record.merge_start_time_s
    completion = record.merge_completion_time_s
    if start is None and completion is None:
        return LaneChangeMeasurement(None, None, "merge_not_started")
    if start is None or not isfinite(start) or start < 0:
        return LaneChangeMeasurement(None, None, "invalid_merge_start_time")
    if completion is None or not isfinite(completion) or completion <= start:
        return LaneChangeMeasurement(start, None, "merge_not_completed")
    return LaneChangeMeasurement(start, completion - start)


def compute(record: ScenarioRecord) -> float | None:
    """Return the actual LCT: observed completion time minus merge start."""
    return observe(record).duration_s
