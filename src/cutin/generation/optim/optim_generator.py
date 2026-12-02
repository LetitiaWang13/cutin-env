"""Search with BO, then keep up to top_k scenarios from the requested level."""

from dataclasses import dataclass, replace
from math import isfinite

from cutin.config import RobustnessTargets
from cutin.core.record import ScenarioRecord
from cutin.evaluation.evaluator import EvaluationResult, Evaluator
from cutin.generation.interface import GenerationResult, Generator
from cutin.generation.optim.translators.aggressiveness import (
    AggressivenessTranslator,
    matching_loss,
    measured_level,
    require_level,
)


@dataclass(frozen=True)
class SearchAttempt:
    """One simulated proposal and the metrics measured from its trajectory."""

    number: int
    record: ScenarioRecord
    evaluation: EvaluationResult
    measured_level: int | None
    matching_loss: float | None

    @property
    def loss(self) -> float | None:
        score = self.matching_loss
        return score if score is not None and isfinite(score) else None


@dataclass(frozen=True)
class SearchReport:
    """Every simulation, plus the target-level selection."""

    targets: RobustnessTargets
    attempts: tuple[SearchAttempt, ...]
    requested_level: int
    top_k: int

    @property
    def scored(self) -> list[SearchAttempt]:
        """Attempts with a finite matching loss, from lowest loss to highest."""
        ranked = [
            (score, attempt)
            for attempt in self.attempts
            if (score := attempt.loss) is not None
        ]
        return [attempt for _, attempt in sorted(ranked, key=lambda item: item[0])]

    @property
    def unscored(self) -> list[SearchAttempt]:
        return [attempt for attempt in self.attempts if attempt.loss is None]

    @property
    def collisions(self) -> list[SearchAttempt]:
        return [attempt for attempt in self.attempts if attempt.evaluation.collision]

    @property
    def near_miss_candidates(self) -> list[SearchAttempt]:
        """Collision-free attempts ranked by minimum ego–cut-in TTC, then gap."""
        ranked: list[tuple[float, float, SearchAttempt]] = []
        for attempt in self.attempts:
            if attempt.evaluation.collision:
                continue
            _, cutin = attempt.evaluation.pairs
            if cutin.min_ttc_s is not None and cutin.min_gap_m is not None:
                ranked.append((cutin.min_ttc_s, cutin.min_gap_m, attempt))
        return [attempt for _, _, attempt in sorted(ranked, key=lambda item: item[:2])]

    @property
    def selection(self) -> GenerationResult:
        """Up to top_k unique non-collision attempts in the requested level."""
        best: dict[tuple[float, float, float, float], SearchAttempt] = {}
        for attempt in self.attempts:
            if attempt.evaluation.collision or attempt.loss is None:
                continue
            if attempt.measured_level != self.requested_level:
                continue
            key = _search_key(attempt.record)
            current = best.get(key)
            if current is None or (attempt.loss, attempt.number) < (
                current.loss,
                current.number,
            ):
                best[key] = attempt
        ordered = sorted(best.values(), key=lambda item: (item.loss, item.number))
        kept = ordered[: self.top_k]
        found = len(kept)
        note = None
        if found < self.top_k:
            note = (
                f"Found {found} scenarios in aggressiveness level "
                f"{self.requested_level}; requested {self.top_k}. "
                "No scenarios from other levels were added."
            )
        return GenerationResult(
            tuple(attempt.record for attempt in kept),
            self.requested_level,
            self.top_k,
            note,
        )


def _search_key(record: ScenarioRecord) -> tuple[float, float, float, float]:
    """Identity of the four searched inputs, ignoring float noise."""
    scenario = record.scenario
    values = (
        scenario.cutin_controller.lane_change_duration_s,
        scenario.cutin_controller.target_gap_m,
        scenario.cutin.speed_mps,
        scenario.cutin.x_m - scenario.ego.x_m,
    )
    return tuple(round(value, 6) for value in values)


class OptimGenerator(Generator):
    def run(self) -> GenerationResult:
        """Return at most top_k scenarios whose measured level is the request."""
        return self.search().selection

    def search(self) -> SearchReport:
        """Run BO on matching loss and retain every attempt, including misses."""
        generation = self.config.generation
        base = generation.base_scenario
        if base is None:
            raise ValueError("generation.base_scenario is required for optimization")
        if type(generation.max_attempts) is not int or generation.max_attempts < 1:
            raise ValueError("generation.max_attempts must be a positive integer")
        if type(generation.top_k) is not int or generation.top_k < 1:
            raise ValueError("generation.top_k must be a positive integer")
        simulation = self.config.simulation
        if simulation.backend != "highway-env":
            raise ValueError('optimization requires the "highway-env" backend')

        level = require_level(generation.aggressiveness)
        targets = self.config.evaluation.robustness_targets
        if targets is None:
            targets = AggressivenessTranslator().translate(level)
        evaluator = Evaluator(
            replace(self.config.evaluation, robustness_targets=targets)
        )

        # Keep the public workflow importable without the optional BO or backend stack.
        from cutin.generation.optim.optimizers.bo.optimizer import (
            DEFAULT_BOUNDS,
            BOOptimizer,
        )
        from cutin.simulation.adapters.highway_env.adapter import HighwayEnvAdapter

        optimizer = BOOptimizer(
            bounds=DEFAULT_BOUNDS if generation.bounds is None else generation.bounds,
            n_initial=generation.n_initial,
            seed=generation.optimizer_seed,
        )
        adapter = HighwayEnvAdapter(simulation)
        attempts: list[SearchAttempt] = []
        for number in range(1, generation.max_attempts + 1):
            parameters = optimizer.suggest()
            duration, gap, speed, offset = map(float, parameters)
            scenario = replace(
                base,
                cutin=replace(base.cutin, x_m=base.ego.x_m + offset, speed_mps=speed),
                cutin_controller=replace(
                    base.cutin_controller,
                    target_gap_m=gap,
                    lane_change_duration_s=duration,
                ),
            )
            record = adapter.run(scenario)
            evaluation = evaluator.evaluate(record)
            ttc_s = evaluation.pairs[1].min_ttc_s
            lct_s = evaluation.lane_change_time_s
            attempt = SearchAttempt(
                number,
                record,
                evaluation,
                measured_level(ttc_s, lct_s),
                matching_loss(ttc_s, lct_s, level),
            )
            attempts.append(attempt)
            # Collisions stay in the report. They train BO only when both
            # measurements exist. They are not eligible for the returned list.
            if attempt.loss is None:
                optimizer.discard()
            else:
                optimizer.update(parameters, attempt.loss)

        return SearchReport(targets, tuple(attempts), level, generation.top_k)
