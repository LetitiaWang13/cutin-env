"""Background optimization jobs for the Web page.

`run_search` repeats the loop of `OptimGenerator.search()` so the page can show
progress and cancel. Proposal, scoring and selection come from the framework:
`BOOptimizer`, `measured_level`, `matching_loss`, `SearchAttempt` and
`SearchReport.selection`. The page only adds progress, cancelling and saving.
"""

from collections import Counter
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from datetime import datetime
from pathlib import Path
from threading import Event, Lock, Thread
from typing import Any

from cutin.config import EvaluationConfig, SimulationConfig
from cutin.core.scenario import ScenarioConfig
from cutin.evaluation.evaluator import Evaluator
from cutin.generation.optim.optim_generator import SearchAttempt, SearchReport
from cutin.generation.optim.translators.aggressiveness import (
    AggressivenessTranslator,
    matching_loss,
    measured_level,
)
from cutin.interfaces.web import storage
from cutin.interfaces.web.inputs import SearchSettings
from cutin.interfaces.web.summary import Warnings, summarize

Progress = Callable[[list[SearchAttempt]], None]


class Cancelled(Exception):
    """Raised inside a search when the person pressed Cancel."""


@dataclass(frozen=True)
class SearchRequest:
    base: ScenarioConfig
    simulation: SimulationConfig
    settings: SearchSettings


def run_search(
    request: SearchRequest, progress: Progress, cancelled: Callable[[], bool]
) -> SearchReport:
    """Default searcher: BO on the matching loss, one simulation per proposal."""
    settings = request.settings
    level = settings.aggressiveness
    targets = AggressivenessTranslator().translate(level)
    evaluator = Evaluator(EvaluationConfig(robustness_targets=targets))
    # Imported here so the page starts without the optional BO and backend stacks.
    from cutin.generation.optim.optimizers.bo.optimizer import (
        DEFAULT_BOUNDS,
        BOOptimizer,
    )
    from cutin.simulation.adapters.highway_env.adapter import HighwayEnvAdapter

    optimizer = BOOptimizer(
        bounds=DEFAULT_BOUNDS,
        n_initial=settings.n_initial,
        seed=settings.optimizer_seed,
    )
    adapter = HighwayEnvAdapter(request.simulation)
    base = request.base
    attempts: list[SearchAttempt] = []
    for number in range(1, settings.max_attempts + 1):
        if cancelled():
            raise Cancelled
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
        if attempt.loss is None:
            optimizer.discard()
        else:
            optimizer.update(parameters, attempt.loss)
        progress(attempts)
    return SearchReport(targets, tuple(attempts), level, settings.top_k)


@dataclass
class SearchJob:
    """One background search. All reads go through `status()` under a lock."""

    identifier: str
    request: SearchRequest
    warnings: Warnings
    name: str
    directory: Path
    searcher: Callable[..., SearchReport]
    on_finish: Callable[[], None]
    state: str = "running"
    completed: int = 0
    best_loss: float | None = None
    in_level: int = 0
    collisions: int = 0
    unscored: int = 0
    levels: dict[str, int] = field(default_factory=dict)
    results: list[dict[str, Any]] = field(default_factory=list)
    note: str | None = None
    error: str | None = None

    def __post_init__(self) -> None:
        self._lock = Lock()
        self._cancel = Event()

    def start(self) -> None:
        Thread(target=self._work, daemon=True).start()

    def cancel(self) -> None:
        self._cancel.set()

    def status(self) -> dict[str, Any]:
        with self._lock:
            settings = self.request.settings
            return {
                "id": self.identifier,
                "state": self.state,
                "completed": self.completed,
                "total": settings.max_attempts,
                "requested_level": settings.aggressiveness,
                "top_k": settings.top_k,
                "best_loss": self.best_loss,
                "in_level": self.in_level,
                "collisions": self.collisions,
                "unscored": self.unscored,
                "levels": dict(self.levels),
                "results": list(self.results),
                "note": self.note,
                "error": self.error,
            }

    def _progress(self, attempts: list[SearchAttempt]) -> None:
        level = self.request.settings.aggressiveness
        counts = Counter(
            "none" if a.measured_level is None else str(a.measured_level)
            for a in attempts
        )
        losses = [a.loss for a in attempts if a.loss is not None]
        with self._lock:
            self.completed = len(attempts)
            self.best_loss = min(losses) if losses else None
            self.levels = dict(counts)
            self.collisions = sum(a.evaluation.collision for a in attempts)
            self.unscored = len(attempts) - len(losses)
            self.in_level = sum(
                a.measured_level == level and not a.evaluation.collision
                for a in attempts
            )

    def _work(self) -> None:
        try:
            report = self.searcher(self.request, self._progress, self._cancel.is_set)
            self._progress(list(report.attempts))
            self._save(report)
        except Cancelled:
            with self._lock:
                self.state = "cancelled"
        except Exception as error:  # Shown in the page; nothing was saved.
            with self._lock:
                self.state = "error"
                self.error = str(error) or type(error).__name__
        finally:
            self.on_finish()

    def _save(self, report: SearchReport) -> None:
        selection = report.selection
        by_record = {id(attempt.record): attempt for attempt in report.attempts}
        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")  # Local time.
        results = []
        for rank, record in enumerate(selection.records, start=1):
            attempt = by_record[id(record)]
            scenario = record.scenario
            metrics = summarize(
                record,
                self.warnings,
                aggressiveness=self.request.settings.aggressiveness,
            )
            metrics["search"] = {
                "rank": rank,
                "kept": len(selection.records),
                "attempt": attempt.number,
                "attempts": len(report.attempts),
                "matching_loss": attempt.loss,
                "requested_level": report.requested_level,
                "parameters": {
                    "lane_change_duration_s": (
                        scenario.cutin_controller.lane_change_duration_s
                    ),
                    "target_gap_m": scenario.cutin_controller.target_gap_m,
                    "cutin_speed_mps": scenario.cutin.speed_mps,
                    "cutin_offset_m": scenario.cutin.x_m - scenario.ego.x_m,
                },
            }
            identifier = f"{stamp}-{self.name}-{rank}"
            storage.save_run(record, metrics, self.directory / identifier)
            results.append(
                {
                    "id": identifier,
                    "rank": rank,
                    "attempt": attempt.number,
                    "loss": attempt.loss,
                }
            )
        with self._lock:
            self.results = results
            self.note = selection.note
            self.state = "done"
