"""Evaluate synthetic motion records with known timings and geometry."""

from dataclasses import replace

import pytest

from cutin.config import EvaluationConfig, RobustnessTargets, SimulationConfig
from cutin.core.record import Frame, ScenarioRecord, VehicleState
from cutin.evaluation.evaluator import Evaluator
from cutin.evaluation.metrics import lct, robustness
from cutin.evaluation.metrics.ttc import PairMinima, TTCUnavailableCounts
from cutin.interfaces.web.inputs import default_scenario


@pytest.fixture
def record() -> ScenarioRecord:
    ego = VehicleState(0, 4, 0, 25, 5, 2, False, None, None)
    initial = Frame(
        tick=0,
        ego=ego,
        front=replace(ego, x_m=20, speed_mps=20),
        cutin=replace(ego, x_m=-15, y_m=0, speed_mps=30),
        cutin_phase="warmup",
    )
    merging = replace(
        initial,
        tick=1,
        front=replace(initial.front, x_m=15),
        cutin=replace(initial.cutin, y_m=3),
        cutin_phase="merge",
    )
    return ScenarioRecord(
        scenario=default_scenario(),
        simulation=SimulationConfig("highway-env", physics_hz=1, controller_hz=1),
        backend_version="test",
        controller_version="test",
        frames=[initial, merging, replace(merging, tick=2)],
        termination_reason="horizon",
        prepare_start_time_s=0.0,
        merge_start_time_s=1.0,
        merge_completion_time_s=None,
    )


def test_evaluation_reports_pair_minima_and_first_ticks(record):
    result = Evaluator(EvaluationConfig()).evaluate(record)

    assert result.pairs == (
        PairMinima("front", 10.0, 1, 2.0, 1),
        PairMinima(
            "cutin", 10.0, 1, 2.0, 1, TTCUnavailableCounts(no_lateral_overlap=1)
        ),
    )
    assert result.merge_start_time_s == 1.0
    assert result.lane_change_time_s is None
    assert result.lane_change_duration_s is None
    assert not result.collision
    assert not result.ego_collision
    assert result.collision_roles == ()
    assert result.robustness is None


def test_ttc_is_unavailable_for_separating_or_laterally_disjoint_pairs(record):
    initial = record.frames[0]
    frame = replace(initial, front=replace(initial.front, speed_mps=30))
    result = Evaluator(EvaluationConfig()).evaluate(replace(record, frames=[frame]))

    assert result.pairs == (
        PairMinima("front", 15.0, 0, None, None, TTCUnavailableCounts(not_closing=1)),
        PairMinima(
            "cutin", None, None, None, None, TTCUnavailableCounts(no_lateral_overlap=1)
        ),
    )


def test_ttc_counts_the_first_exclusion_reason_for_each_frame(record):
    frame = record.frames[1]
    cutin = frame.cutin
    cutin_states = (
        replace(cutin, x_m=-4, y_m=0),
        replace(cutin, x_m=-4, speed_mps=25),
        replace(cutin, speed_mps=25),
        replace(cutin, speed_mps=float("inf")),
        cutin,
    )
    frames = [
        replace(frame, tick=tick, cutin=state)
        for tick, state in enumerate(cutin_states)
    ]

    result = Evaluator(EvaluationConfig()).evaluate(replace(record, frames=frames))

    assert result.pairs[1] == PairMinima(
        "cutin",
        -1.0,
        1,
        2.0,
        4,
        TTCUnavailableCounts(
            no_lateral_overlap=1, nonpositive_gap=1, not_closing=1, invalid_ttc=1
        ),
    )
    assert not result.collision


def test_lct_is_duration_and_onset_stays_available(record):
    follow = replace(record.frames[-1], cutin_phase="follow")
    completed = replace(
        record,
        frames=[*record.frames[:-1], follow],
        merge_start_time_s=0.0,
        merge_completion_time_s=2.0,
    )

    result = Evaluator(EvaluationConfig()).evaluate(completed)
    assert lct.compute(completed) == result.lane_change_time_s == 2.0
    assert result.lane_change_duration_s == 2.0
    assert result.merge_start_time_s == 0.0


@pytest.mark.parametrize(
    ("ego_collided", "roles"),
    [(True, ("ego", "cutin")), (False, ("front", "cutin"))],
)
def test_collision_at_tick_zero_identifies_involved_roles(record, ego_collided, roles):
    initial = record.frames[0]
    frame = replace(
        initial,
        ego=replace(initial.ego, collided=ego_collided),
        front=replace(initial.front, collided=not ego_collided),
        cutin=replace(initial.cutin, collided=True),
    )
    collided = replace(record, frames=[frame], termination_reason="collision")

    result = Evaluator(EvaluationConfig()).evaluate(collided)

    assert result.collision
    assert result.ego_collision is ego_collided
    assert result.first_collision_tick == 0
    assert result.first_ego_collision_tick == (0 if ego_collided else None)
    assert result.collision_roles == roles


@pytest.mark.parametrize(
    ("ttc_lower", "lct_lower", "score"),
    [
        (1.75, 0.5, 0.25),
        (2.0, 0.8, 0.0),
        (1.0, 1.0, 0.0),
        (1.0, 1.5, -0.5),
        (2.5, 0.5, -0.5),
    ],
)
def test_robustness_scores_the_ego_cutin_pair(record, ttc_lower, lct_lower, score):
    started = replace(
        record,
        frames=[
            replace(frame, front=replace(frame.front, x_m=10))
            for frame in record.frames
        ],
        merge_completion_time_s=2.0,
    )
    config = EvaluationConfig(RobustnessTargets(ttc_lower, lct_lower))

    result = Evaluator(config).evaluate(started)

    assert result.pairs[0].min_ttc_s == 1.0
    assert result.pairs[1].min_ttc_s == 2.0
    assert result.robustness == robustness.RobustnessResult(
        score, 2.0 - ttc_lower, 1.0 - lct_lower
    )
    assert robustness.compute(started, config) == result.robustness


def test_robustness_requires_a_valid_cutin_ttc(record):
    disjoint_frames = [
        replace(frame, cutin=replace(frame.cutin, y_m=0)) for frame in record.frames
    ]
    replay = replace(record, frames=disjoint_frames, merge_completion_time_s=2.0)
    config = EvaluationConfig(RobustnessTargets(2.5, 2.0))

    result = Evaluator(config).evaluate(replay)

    assert result.robustness == robustness.RobustnessResult(
        None, None, -1.0, ("no_valid_cutin_ttc",)
    )


def test_collision_is_reported_when_both_score_measurements_are_unavailable(record):
    initial = record.frames[0]
    collision = replace(initial, ego=replace(initial.ego, collided=True))
    replay = replace(
        record,
        frames=[collision],
        merge_start_time_s=None,
        termination_reason="collision",
    )
    config = EvaluationConfig(RobustnessTargets(2.5, 2.0))

    result = Evaluator(config).evaluate(replay)

    assert result.ego_collision
    assert result.robustness == robustness.RobustnessResult(
        None, None, None, ("no_valid_cutin_ttc", "merge_not_started")
    )


@pytest.mark.parametrize(
    ("start", "completion", "reason"),
    [
        (None, None, "merge_not_started"),
        (None, 2.0, "invalid_merge_start_time"),
        (-1.0, None, "invalid_merge_start_time"),
        (float("nan"), 2.0, "invalid_merge_start_time"),
    ],
)
def test_robustness_explains_missing_lct(record, start, completion, reason):
    replay = replace(
        record, merge_start_time_s=start, merge_completion_time_s=completion
    )
    config = EvaluationConfig(RobustnessTargets(2.5, 2.0))

    result = Evaluator(config).evaluate(replay)

    assert result.lane_change_time_s is None
    assert result.robustness == robustness.RobustnessResult(None, -0.5, None, (reason,))


@pytest.mark.parametrize(
    ("completion", "reason"),
    [
        (None, "merge_not_completed"),
        (0.5, "invalid_merge_completion_time"),
        (float("nan"), "invalid_merge_completion_time"),
    ],
)
def test_missing_completion_keeps_onset_but_prevents_scoring(
    record, completion, reason
):
    replay = replace(record, merge_completion_time_s=completion)
    config = EvaluationConfig(RobustnessTargets(2.5, 2.0))

    result = Evaluator(config).evaluate(replay)

    assert result.merge_start_time_s == 1.0
    assert result.lane_change_time_s is None
    assert result.lane_change_duration_s is None
    assert result.robustness == robustness.RobustnessResult(None, -0.5, None, (reason,))


@pytest.mark.parametrize("invalid", [-1.0, float("inf"), float("nan"), True])
def test_ttc_floor_requires_a_finite_nonnegative_value(invalid):
    with pytest.raises(ValueError, match="ttc_lower_s"):
        RobustnessTargets(invalid, 2.0)


@pytest.mark.parametrize("invalid", [-1.0, float("inf"), float("nan"), True])
def test_lct_floor_requires_a_finite_nonnegative_value(invalid):
    with pytest.raises(ValueError, match="lct_lower_s"):
        RobustnessTargets(0.0, invalid)
