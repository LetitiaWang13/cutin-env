"""Run Bayesian optimization against the existing TTC/LCT robustness score."""

from dataclasses import replace
from math import isfinite

from cutin.core.record import ScenarioRecord
from cutin.evaluation.evaluator import Evaluator
from cutin.generation.interface import Generator
from cutin.generation.optim.translators.aggressiveness import AggressivenessTranslator


class OptimGenerator(Generator):
    def run(self) -> list[ScenarioRecord]:
        """Return scored runs from lowest to highest observed robustness."""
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
        scored: list[tuple[float, ScenarioRecord]] = []
        for _ in range(generation.max_attempts):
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
            robustness = evaluator.evaluate(record).robustness
            score = robustness.score_s if robustness is not None else None
            if score is None or not isfinite(score):
                optimizer.discard()
                continue
            optimizer.update(parameters, score)
            scored.append((score, record))

        scored.sort(key=lambda item: item[0])
        return [record for _, record in scored]
