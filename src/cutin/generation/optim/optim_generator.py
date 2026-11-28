"""Run Bayesian optimization against the existing TTC/LCT robustness score."""

from dataclasses import dataclass, replace
from math import isfinite

from cutin.config import RobustnessTargets
from cutin.core.record import ScenarioRecord
from cutin.evaluation.evaluator import EvaluationResult, Evaluator
from cutin.generation.interface import Generator
from cutin.generation.optim.translators.aggressiveness import AggressivenessTranslator


@dataclass(frozen=True)
class SearchAttempt:
    """One simulated proposal and the metrics measured from its trajectory."""

    number: int
    record: ScenarioRecord
    evaluation: EvaluationResult

    @property
    def ag_score_s(self) -> float | None:
        robustness = self.evaluation.robustness
        score = robustness.score_s if robustness is not None else None
        return score if score is not None and isfinite(score) else None


@dataclass(frozen=True)
class SearchReport:
    """All simulations in proposal order, with views for comparing outcomes."""

    targets: RobustnessTargets
    attempts: tuple[SearchAttempt, ...]

    @property
    def scored(self) -> list[SearchAttempt]:
        """Attempts with a finite score, ordered from lowest score to highest."""
        ranked = [
            (score, attempt)
            for attempt in self.attempts
            if (score := attempt.ag_score_s) is not None
        ]
        return [attempt for _, attempt in sorted(ranked, key=lambda item: item[0])]

    @property
    def unscored(self) -> list[SearchAttempt]:
        return [attempt for attempt in self.attempts if attempt.ag_score_s is None]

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


class OptimGenerator(Generator):
    def run(self) -> list[ScenarioRecord]:
        """Return scored runs from lowest to highest observed robustness."""
        return [attempt.record for attempt in self.search().scored]

    def search(self) -> SearchReport:
        """Run BO and retain every simulated attempt, including unscored runs."""
        generation = self.config.generation
        base = generation.base_scenario
        if base is None:
            raise ValueError("generation.base_scenario is required for optimization")
        if type(generation.max_attempts) is not int or generation.max_attempts < 1:
            raise ValueError("generation.max_attempts must be a positive integer")
        simulation = self.config.simulation
        if simulation.backend != "highway-env":
            raise ValueError('optimization requires the "highway-env" backend')

        targets = self.config.evaluation.robustness_targets
        if targets is None:
            targets = AggressivenessTranslator().translate(generation.aggressiveness)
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
            attempt = SearchAttempt(number, record, evaluator.evaluate(record))
            attempts.append(attempt)
            score = attempt.ag_score_s
            if score is None:
                optimizer.discard()
            else:
                optimizer.update(parameters, score)

        return SearchReport(targets, tuple(attempts))
