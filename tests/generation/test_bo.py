"""GP/EI numerics and feedback from the scenario evaluator."""

import unittest
import warnings
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from cutin.config import EvaluationConfig, GenerationConfig, InterfaceConfig, UserConfig
from cutin.core.record import Frame, ScenarioRecord, VehicleState
from cutin.evaluation.evaluator import Evaluator
from cutin.generation.optim.translators.aggressiveness import (
    AggressivenessTranslator,
)
from cutin.interfaces.web.inputs import default_scenario, default_simulation
from cutin.run import run, run_search

try:
    from cutin.generation.optim.optimizers.bo.optimizer import (
        DEFAULT_BOUNDS,
        PARAMETER_NAMES,
        BOOptimizer,
    )
except ModuleNotFoundError as error:
    if error.name in {"scipy", "sklearn"}:
        raise unittest.SkipTest(
            "install the BO dependencies to run these tests"
        ) from error
    raise


def synthetic_score(point):
    """A deterministic numerical objective, not a driving metric."""
    bounds = np.asarray(DEFAULT_BOUNDS)
    unit = (point - bounds[:, 0]) / (bounds[:, 1] - bounds[:, 0])
    return float(np.sum((unit - [0.25, 0.4, 0.6, 0.7]) ** 2) - 0.1)


class BOOptimizerTests(unittest.TestCase):
    def setUp(self):
        # Kernel-bound warnings are expected on deliberately tiny toy datasets.
        self.warning_context = warnings.catch_warnings()
        self.warning_context.__enter__()
        from sklearn.exceptions import ConvergenceWarning

        warnings.simplefilter("ignore", ConvergenceWarning)

    def tearDown(self):
        self.warning_context.__exit__(None, None, None)

    def make_optimizer(self, **kwargs):
        settings = {
            "n_initial": 3,
            "seed": 17,
            "acquisition_samples": 24,
            "acquisition_restarts": 1,
        }
        settings.update(kwargs)
        return BOOptimizer(**settings)

    def test_default_order_and_bounds(self):
        self.assertEqual(
            PARAMETER_NAMES,
            (
                "lane_change_duration_s",
                "target_gap_m",
                "initial_speed_mps",
                "initial_relative_distance_m",
            ),
        )
        optimizer = BOOptimizer()
        np.testing.assert_equal(optimizer.bounds, DEFAULT_BOUNDS)
        self.assertEqual(optimizer.X.shape, (0, 4))
        self.assertEqual(optimizer.Y.shape, (0, 1))

    def test_30_initial_observations_then_real_gp_ei_proposal(self):
        optimizer = self.make_optimizer(n_initial=30)
        for _ in range(30):
            point = optimizer.suggest()
            self.assertIsNone(optimizer._gp)
            optimizer.update(point, synthetic_score(point))
        point = optimizer.suggest()
        self.assertIsNotNone(optimizer._gp)
        self.assertEqual(optimizer._gp.X_train_.shape, (30, 4))
        self.assertTrue(np.all(optimizer._gp.X_train_ >= 0))
        self.assertTrue(np.all(optimizer._gp.X_train_ <= 1))
        optimizer.update(point, synthetic_score(point))
        self.assertEqual(optimizer.X.shape, (31, 4))
        self.assertEqual(optimizer.Y.shape, (31, 1))

    def test_multiple_real_bo_steps_use_observed_scores(self):
        optimizer = self.make_optimizer()
        for _ in range(6):
            point = optimizer.suggest()
            self.assertTrue(np.all(point >= optimizer.bounds[:, 0]))
            self.assertTrue(np.all(point <= optimizer.bounds[:, 1]))
            score = synthetic_score(point)
            optimizer.update(point, score)
            self.assertEqual(optimizer.Y[-1, 0], score)
        np.testing.assert_allclose(
            optimizer.Y[:, 0], [synthetic_score(x) for x in optimizer.X]
        )
        self.assertEqual(len(np.unique(optimizer.X, axis=0)), 6)

    def test_gp_predictions_change_after_feedback(self):
        optimizer = self.make_optimizer(n_initial=2)
        for _ in range(2):
            point = optimizer.suggest()
            optimizer.update(point, synthetic_score(point))
        point = optimizer.suggest()
        self.assertEqual(len(optimizer._gp.X_train_), 2)
        optimizer.update(point, -1.2)
        optimizer.suggest()
        self.assertEqual(len(optimizer._gp.X_train_), 3)
        self.assertFalse(optimizer._model_dirty)

    def test_expected_improvement_formula_and_zero_sigma_limit(self):
        optimizer = self.make_optimizer()
        optimizer._Y = np.array([[0.0]])
        optimizer._gp = SimpleNamespace(
            predict=lambda X, return_std: (
                np.array([0.0, -1.0, 1.0]),
                np.array([1.0, 0.0, 0.0]),
            )
        )
        ei = optimizer._expected_improvement(np.zeros((3, 4)))
        np.testing.assert_allclose(ei, [1 / np.sqrt(2 * np.pi), 1.0, 0.0])

    def test_seed_reproduces_random_and_bo_sequence(self):
        first = self.make_optimizer(n_initial=2)
        second = self.make_optimizer(n_initial=2)
        for _ in range(4):
            x1, x2 = first.suggest(), second.suggest()
            np.testing.assert_allclose(x1, x2, rtol=0, atol=1e-10)
            first.update(x1, synthetic_score(x1))
            second.update(x2, synthetic_score(x2))

    def test_one_outstanding_suggestion(self):
        optimizer = self.make_optimizer()
        point = optimizer.suggest()
        with self.assertRaises(RuntimeError):
            optimizer.suggest()
        optimizer.update(point, 0.3)
        optimizer.suggest()

    def test_update_without_suggestion_rejected(self):
        with self.assertRaises(RuntimeError):
            self.make_optimizer().update([2, 2, 15, 0], 0.0)

    def test_mismatched_parameters_rejected_without_consuming_pending(self):
        optimizer = self.make_optimizer()
        point = optimizer.suggest()
        changed = point.copy()
        changed[0] += 0.01
        with self.assertRaises(ValueError):
            optimizer.update(changed, 0.0)
        self.assertEqual(len(optimizer.X), 0)
        optimizer.update(point, 0.0)

    def test_invalid_scores_leave_pending_observation_available(self):
        optimizer = self.make_optimizer()
        point = optimizer.suggest()
        for score in (None, np.nan, np.inf, -np.inf, True, [0.1], {"rho": 0.1}, "0.1"):
            with self.subTest(score=score), self.assertRaises(ValueError):
                optimizer.update(point, score)
        self.assertEqual(len(optimizer.Y), 0)
        optimizer.update(point, np.float64(-0.2))
        self.assertEqual(optimizer.Y[0, 0], -0.2)

    def test_discard_excludes_pending_point_without_training_on_it(self):
        optimizer = self.make_optimizer()
        point = optimizer.suggest()
        optimizer.discard()
        self.assertEqual(optimizer.Y.shape, (0, 1))
        unit_point = (point - optimizer.bounds[:, 0]) / np.diff(optimizer.bounds)[:, 0]
        self.assertFalse(optimizer._is_novel(unit_point[None, :])[0])
        optimizer.update(optimizer.suggest(), 0.0)
        self.assertEqual(optimizer.Y[0, 0], 0.0)

    def test_generation_feeds_observed_aggressiveness_scores_to_bo(self):
        base = replace(default_scenario(), duration_s=14)
        bounds = ((2, 2.5), (11, 20), (21, 24.5), (28, 40))
        generation = GenerationConfig(
            base_scenario=base, max_attempts=16, n_initial=2, bounds=bounds
        )
        config = UserConfig(
            generation, default_simulation(), EvaluationConfig(), InterfaceConfig()
        )
        optimizer = self.make_optimizer(n_initial=generation.n_initial, bounds=bounds)
        with patch(
            "cutin.generation.optim.optimizers.bo.optimizer.BOOptimizer",
            return_value=optimizer,
        ) as create_optimizer:
            report = run_search(config)

        create_optimizer.assert_called_once_with(bounds=bounds, n_initial=2, seed=17)
        self.assertIsNotNone(optimizer._gp)
        updated = [
            attempt for attempt in report.attempts if attempt.score_s is not None
        ]
        self.assertEqual(len(updated), len(optimizer.X))
        np.testing.assert_allclose(
            optimizer.Y[:, 0],
            [attempt.objective_s(report.requested_level) for attempt in updated],
        )
        for attempt, row in zip(updated, optimizer.X, strict=True):
            scenario = attempt.record.scenario
            np.testing.assert_allclose(
                row,
                [
                    scenario.cutin_controller.lane_change_duration_s,
                    scenario.cutin_controller.target_gap_m,
                    scenario.cutin.speed_mps,
                    scenario.cutin.x_m - base.ego.x_m,
                ],
            )
            self.assertEqual(scenario.ego, base.ego)
            self.assertEqual(scenario.front, base.front)
        result = report.selection
        self.assertLessEqual(len(result.records), generation.top_k)
        self.assertEqual(result.requested_level, generation.aggressiveness)
        self.assertEqual(result.top_k, generation.top_k)
        if len(result.records) < generation.top_k:
            self.assertIn(f"Found {len(result.records)}", result.note)
        else:
            self.assertIsNone(result.note)
        evaluator = Evaluator(EvaluationConfig(report.targets))
        for record in result.records:
            evaluation = evaluator.evaluate(record)
            self.assertFalse(evaluation.collision)
            self.assertGreater(evaluation.robustness.score_s, 0)
        self.assertEqual(base.cutin.x_m, 90)

    def _scripted_search(self, specs, *, top_k=5, level=3, api="search"):
        simulation = default_simulation()
        base = default_scenario()
        points = []
        seen = {}
        for name, *_rest in specs:
            if name not in seen:
                seen[name] = float(len(seen) + 1)
            points.append(np.array([2.5, 12.0, 22.0, seen[name]], dtype=float))

        class Scripted:
            def __init__(self):
                self._points = iter(points)
                self.pending = None
                self.updates = []
                self.discards = 0

            def suggest(self):
                self.pending = next(self._points).copy()
                return self.pending

            def update(self, parameters, score):
                self.updates.append(float(score))
                self.pending = None

            def discard(self):
                self.discards += 1
                self.pending = None

        outcomes = iter(specs)

        def simulate(scenario):
            _name, ttc, lct, collision = next(outcomes)
            ego = VehicleState(scenario.ego.x_m, 4, 0, 25, 5, 2, collision, None, None)
            front = replace(ego, x_m=scenario.ego.x_m + 120, collided=False)
            if ttc is None:
                cutin = replace(ego, y_m=0, speed_mps=25)
            else:
                cutin = replace(
                    ego,
                    x_m=scenario.ego.x_m + ttc * 5 + 5,
                    speed_mps=20,
                    collided=collision,
                )
            start = None if lct is None else 0.5
            completion = None if lct is None else 0.5 + lct
            return ScenarioRecord(
                scenario,
                simulation,
                "test",
                "test",
                [
                    Frame(
                        0, ego, front, cutin, "merge" if start is not None else "warmup"
                    )
                ],
                "collision" if collision else "horizon",
                start,
                start,
                completion,
            )

        generation = GenerationConfig(
            base_scenario=base,
            aggressiveness=level,
            max_attempts=len(specs),
            n_initial=2,
            top_k=top_k,
            bounds=DEFAULT_BOUNDS,
        )
        config = UserConfig(
            generation, simulation, EvaluationConfig(), InterfaceConfig()
        )
        scripted = Scripted()
        with (
            patch(
                "cutin.generation.optim.optimizers.bo.optimizer.BOOptimizer",
                return_value=scripted,
            ),
            patch(
                "cutin.simulation.adapters.highway_env.adapter.HighwayEnvAdapter.run",
                side_effect=simulate,
            ),
        ):
            report = run(config) if api == "run" else run_search(config)
        return report, scripted

    def test_run_keeps_five_distinct_scenarios_with_lowest_passing_scores(self):
        specs = [
            ("a", 3.3, 3.5, False),
            ("b", 3.5, 3.5, False),
            ("c", 3.7, 3.5, False),
            ("d", 3.9, 3.5, False),
            ("e", 4.1, 3.5, False),
            ("f", 3.2, 3.5, False),
            ("a", 3.3, 3.2, False),
            ("g", 5.5, 4.1, False),
            ("h", 3.4, 3.4, True),
            ("i", None, None, False),
            ("j", 2.9, 3.3, False),
            ("k", 3.0, 3.4, False),
        ]
        report, scripted = self._scripted_search(specs)
        np.testing.assert_allclose(
            scripted.updates, [0.3, 0.4, 0.4, 0.4, 0.4, 0.2, 0.1, 13, 12.3, 12.1, 12]
        )
        self.assertEqual(scripted.discards, 1)
        boundary = report.attempts[-1]
        self.assertEqual(boundary.measured_level, 3)
        self.assertEqual(boundary.score_s, 0.0)
        self.assertFalse(boundary.eligible(3))
        result = report.selection
        self.assertIsNone(result.note)
        self.assertEqual(len(result.records), 5)
        self.assertEqual(result.requested_level, 3)
        evaluator = Evaluator(EvaluationConfig(report.targets))
        observed = []
        for record in result.records:
            evaluation = evaluator.evaluate(record)
            self.assertFalse(evaluation.collision)
            observed.append(evaluation.robustness.score_s)
        np.testing.assert_allclose(observed, [0.1, 0.2, 0.4, 0.4, 0.4])
        offsets = [r.scenario.cutin.x_m - r.scenario.ego.x_m for r in result.records]
        self.assertEqual(offsets, [1, 6, 2, 3, 4])

    def test_shortage_returns_the_matches_found_without_padding(self):
        specs = [
            ("a", 3.2, 3.3, False),
            ("b", 3.5, 3.4, False),
            ("c", 3.6, 3.5, False),
            ("d", 6.0, 4.1, False),
            ("e", 1.5, 1.6, False),
            ("f", 2.9, 3.3, False),
        ]
        result, _scripted = self._scripted_search(specs, api="run")
        self.assertEqual(len(result.records), 3)
        self.assertEqual(
            result.note, "Found 3 scenarios in measured Ag 3. Requested 5."
        )
        targets = AggressivenessTranslator().translate(3)
        evaluator = Evaluator(EvaluationConfig(targets))
        for record in result.records:
            self.assertGreater(evaluator.evaluate(record).robustness.score_s, 0)

    def test_ag_1_does_not_keep_ag_5_or_single_limit_matches(self):
        report, scripted = self._scripted_search(
            [
                ("a", 8.8, 4.1, False),
                ("b", 1.5, 4.1, False),
                ("c", 7.0, 4.1, False),
                ("d", 8.8, 3.5, False),
            ],
            level=1,
        )
        ag1, *rejected = report.attempts
        self.assertEqual([a.measured_level for a in report.attempts], [1, 5, 2, None])
        self.assertFalse(any(a.meets_target for a in rejected))
        self.assertEqual(report.selection.records, (ag1.record,))
        self.assertLess(scripted.updates[0], min(scripted.updates[1:]))

    def test_top_k_must_be_a_positive_integer(self):
        config = UserConfig(
            GenerationConfig(base_scenario=default_scenario(), top_k=True),
            default_simulation(),
            EvaluationConfig(),
            InterfaceConfig(),
        )
        with self.assertRaisesRegex(ValueError, "top_k"):
            run_search(config)

    def test_search_reports_early_and_late_collisions_and_ranks_near_misses(self):
        simulation = default_simulation()
        config = UserConfig(
            GenerationConfig(
                base_scenario=default_scenario(), max_attempts=5, bounds=DEFAULT_BOUNDS
            ),
            simulation,
            EvaluationConfig(),
            InterfaceConfig(),
        )
        optimizer = self.make_optimizer(n_initial=10)
        outcomes = iter(
            [
                (5, 20, True, False),
                (10, 20, False, True),
                (5, 20, False, True),
                (2, 23, False, False),
                (5, 20, True, True),
            ]
        )

        def simulate(scenario):
            gap, speed, collision, completed = next(outcomes)
            ego = VehicleState(50, 4, 0, 25, 5, 2, False, None, None)
            front = replace(ego, x_m=170)
            cutin = replace(ego, x_m=55 + gap, speed_mps=speed)
            start = None if collision and not completed else 0.0
            initial = Frame(
                0, ego, front, cutin, "prepare" if start is None else "merge"
            )
            frames = [initial, replace(initial, tick=1)]
            if collision:
                frames.append(
                    Frame(
                        2,
                        replace(ego, collided=True),
                        front,
                        replace(cutin, x_m=54, collided=True),
                        initial.cutin_phase,
                    )
                )
            return ScenarioRecord(
                scenario,
                simulation,
                "test",
                "test",
                frames,
                "collision" if collision else "horizon",
                0.0,
                start,
                1 / simulation.physics_hz if completed else None,
            )

        with (
            patch(
                "cutin.generation.optim.optimizers.bo.optimizer.BOOptimizer",
                return_value=optimizer,
            ),
            patch(
                "cutin.simulation.adapters.highway_env.adapter.HighwayEnvAdapter.run",
                side_effect=simulate,
            ),
        ):
            report = run_search(config)

        self.assertEqual(
            [attempt.number for attempt in report.attempts], [1, 2, 3, 4, 5]
        )
        self.assertEqual([attempt.number for attempt in report.collisions], [1, 5])
        self.assertEqual([attempt.number for attempt in report.unscored], [1, 4])
        early = report.collisions[0]
        self.assertEqual(
            early.evaluation.robustness.unavailable_reasons, ("merge_not_started",)
        )
        self.assertIsNone(early.score_s)
        self.assertEqual(early.evaluation.pairs[1].min_ttc_s, 1.0)
        scored = [attempt for attempt in report.attempts if attempt.score_s is not None]
        self.assertEqual([attempt.number for attempt in scored], [2, 3, 5])
        np.testing.assert_allclose(
            optimizer.Y[:, 0],
            [attempt.objective_s(report.requested_level) for attempt in scored],
        )
        self.assertEqual(
            [attempt.number for attempt in report.scored],
            [
                attempt.number
                for attempt in sorted(scored, key=lambda item: item.score_s)
            ],
        )
        self.assertEqual([a.number for a in report.near_miss_candidates], [4, 3, 2])

    def test_invalid_parameter_shapes_rejected(self):
        optimizer = self.make_optimizer()
        point = optimizer.suggest()
        for value in (point[None, :], [1, 2], [np.nan] * 4):
            with self.subTest(value=value), self.assertRaises(ValueError):
                optimizer.update(value, 0.0)

    def test_invalid_constructor_arguments(self):
        cases = (
            {"bounds": [[0, 0]] * 4},
            {"bounds": [[0, np.inf]] * 4},
            {"bounds": [[0, 1]] * 3},
            {"n_initial": 0},
            {"n_initial": True},
            {"acquisition_samples": 0},
            {"acquisition_restarts": 0},
            {"seed": -1},
            {"seed": True},
            {"noise_variance": 0},
            {"noise_variance": np.nan},
            {"noise_variance": True},
        )
        for settings in cases:
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                BOOptimizer(**settings)

    def test_returned_arrays_cannot_mutate_internal_state(self):
        optimizer = self.make_optimizer()
        point = optimizer.suggest()
        saved = point.copy()
        point[:] = -100
        optimizer.update(saved, 0.2)
        optimizer.X[:] = -100
        optimizer.Y[:] = -100
        optimizer.bounds[:] = -100
        np.testing.assert_array_equal(optimizer.X[0], saved)
        self.assertEqual(optimizer.Y[0, 0], 0.2)
        np.testing.assert_array_equal(optimizer.bounds, DEFAULT_BOUNDS)

    def test_flat_objective_still_proposes_a_distinct_point(self):
        optimizer = self.make_optimizer(n_initial=2)
        for _ in range(3):
            point = optimizer.suggest()
            optimizer.update(point, 0.0)
        self.assertEqual(len(np.unique(optimizer.X, axis=0)), 3)

    def test_failed_local_refinement_keeps_ei_ranked_pool_candidate(self):
        optimizer = self.make_optimizer(n_initial=2)
        for _ in range(2):
            point = optimizer.suggest()
            optimizer.update(point, synthetic_score(point))
        failure = SimpleNamespace(success=False, x=np.full(4, np.nan))
        target = "cutin.generation.optim.optimizers.bo.optimizer.minimize"
        with patch(target, return_value=failure):
            point = optimizer.suggest()
        optimizer.update(point, synthetic_score(point))
        self.assertEqual(len(optimizer.Y), 3)

    def test_nonfinite_gp_predictions_do_not_issue_a_candidate(self):
        optimizer = self.make_optimizer()
        optimizer._Y = np.array([[0.0]])
        optimizer._gp = SimpleNamespace(
            predict=lambda X, return_std: (np.array([np.nan]), np.array([1.0]))
        )
        with self.assertRaises(ArithmeticError):
            optimizer._expected_improvement(np.zeros((1, 4)))

    def test_custom_physical_bounds_are_used(self):
        bounds = np.array([[3, 4], [4, 5], [20, 21], [30, 31]])
        optimizer = self.make_optimizer(bounds=bounds)
        point = optimizer.suggest()
        self.assertTrue(np.all(point >= bounds[:, 0]))
        self.assertTrue(np.all(point <= bounds[:, 1]))


if __name__ == "__main__":
    unittest.main()
