"""Search with BO and keep up to top_k scenarios in the requested level."""

from dataclasses import dataclass, replace
from math import isfinite

from cutin.config import RobustnessTargets
from cutin.core.record import ScenarioRecord
from cutin.evaluation.evaluator import EvaluationResult, Evaluator
from cutin.generation.interface import GenerationResult, Generator
from cutin.generation.optim.translators.aggressiveness import (
    AggressivenessTranslator,
    measured_level,
    require_level,
)
from cutin.generation.optim.translators.searchspace import SearchSpaceTranslator


@dataclass(frozen=True)
class SearchAttempt:
    """One simulated proposal and the metrics measured from its trajectory."""

    number: int
    record: ScenarioRecord
    evaluation: EvaluationResult
    measured_level: int | None

    @property
    def score_s(self) -> float | None:
        robustness = self.evaluation.robustness
        score = robustness.score_s if robustness is not None else None
        return score if score is not None and isfinite(score) else None

    @property
    def meets_target(self) -> bool:
        score = self.score_s
        return score is not None and score > 0

    def eligible(self, requested_level: int) -> bool:
        return (
            self.meets_target
            and self.measured_level == requested_level
            and not self.evaluation.collision
        )

    def objective_s(self, level: int) -> float | None:
        """Rank eligible attempts ahead of collisions and out-of-band attempts."""
        score = self.score_s
        if score is None or self.eligible(level):
            return score
        # The search horizon bounds the observed LCT and thus all eligible scores.
        return self.record.scenario.duration_s + abs(score)


@dataclass(frozen=True)
class SearchReport:
    """Every simulation, plus the target-level selection."""

    targets: RobustnessTargets
    attempts: tuple[SearchAttempt, ...]
    requested_level: int
    top_k: int

    @property
    def scored(self) -> list[SearchAttempt]:
        """Attempts with a finite robustness score, ordered from lowest to highest."""
        ranked = [
            (score, attempt)
            for attempt in self.attempts
            if (score := attempt.score_s) is not None
        ]
        return [attempt for _, attempt in sorted(ranked, key=lambda item: item[0])]

    @property
    def unscored(self) -> list[SearchAttempt]:
        return [attempt for attempt in self.attempts if attempt.score_s is None]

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
        """Up to top_k unique collision-free attempts in the requested level."""
        best: dict[tuple[float, float, float, float], SearchAttempt] = {}
        for attempt in self.scored:
            if attempt.eligible(self.requested_level):
                best.setdefault(_search_key(attempt.record), attempt)
        kept = list(best.values())[: self.top_k]
        found = len(kept)
        note = None
        if found < self.top_k:
            note = (
                f"Found {found} scenarios in measured Ag {self.requested_level}. "
                f"Requested {self.top_k}."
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
        """Return at most top_k scenarios in the requested level."""
        return self.search().selection

    def search(self) -> SearchReport:
        """Search for the smallest positive robustness and report all attempts."""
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
        from cutin.generation.optim.optimizers.bo.optimizer import BOOptimizer
        from cutin.simulation.adapters.highway_env.adapter import HighwayEnvAdapter

        space = SearchSpaceTranslator().translate(
            base, simulation, targets, bounds=generation.bounds
        )
        optimizer = BOOptimizer(
            bounds=space.bounds,
            n_initial=generation.n_initial,
            seed=generation.optimizer_seed,
        )
        adapter = HighwayEnvAdapter(simulation)
        attempts: list[SearchAttempt] = []
        for number in range(1, generation.max_attempts + 1):
            parameters = optimizer.suggest()
            record = adapter.run(space.build_scenario(parameters))
            evaluation = evaluator.evaluate(record)
            ttc_s = evaluation.pairs[1].min_ttc_s
            lct_s = evaluation.lane_change_time_s
            attempt = SearchAttempt(
                number,
                record,
                evaluation,
                measured_level(ttc_s, lct_s),
            )
            attempts.append(attempt)
            objective = attempt.objective_s(level)
            if objective is None:
                optimizer.discard()
            else:
                optimizer.update(parameters, objective)

        return SearchReport(targets, tuple(attempts), level, generation.top_k)
