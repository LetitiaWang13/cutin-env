# Cut-in scenario generator

A course project for risky cut-in scenario generation using STL/robustness-based
falsification and Bayesian optimization. The framework lives in `src/cutin/` and is under development.

See [DEVELOPMENT_PLAN.md](DEVELOPMENT_PLAN.md) for component work blocks,
shared-interface decisions, and the next integration milestones.

## Status

- `src/cutin/`: concrete scenario/record models, native IDM, four-phase cut-in,
  the headless highway-env adapter, and basic trajectory evaluation are implemented.
  The Python generator uses observed TTC/LCT robustness as the Bayesian
  optimization objective. The CLI serves the local Web page with `cutin web`.
- `tests/simulation/adapters/highway_env/`: real controller and adapter integration
  tests, including complete motion records and JSON export.
- `tests/test_skeleton.py`: public import and generation configuration checks.

Controller/execution settings and concrete scenario/record schemas are defined.
Generation exposes an aggressiveness level, and evaluation accepts optional
robustness targets. Interface configuration is a placeholder.

## New package structure

```text
src/cutin/
  run.py                              Minimal user workflow entry
  config.py                           User configuration sections
  core/
    scenario.py                       Resolved ScenarioConfig
    record.py                         ScenarioRecord
  generation/
    interface.py                      Generator interface
    optim/
      optim_generator.py              OptimGenerator; owns the optimization loop
      translators/
        aggressiveness.py             Aggressiveness -> evaluation settings
        searchspace.py                Conditions -> searchable parameters
      optimizers/
        interface.py                  Candidate proposal/feedback interface
        random/optimizer.py           RandomOptimizer skeleton
        bo/optimizer.py               Sequential GP/EI proposal and feedback
  simulation/
    interface.py                      Simulator interface
    adapters/
      highway_env/
        adapter.py                    Backend translation and physics loop
        controllers/
          idm.py                      Per-vehicle native IDM wrapper
          cutin.py                    Four-phase constant-speed cut-in control
  evaluation/
    evaluator.py                      Pair minima, lane-change time, collision details
    metrics/                          TTC, LCT, and target robustness
  interfaces/
    cli.py                            `cutin web` command; other commands pending
    web/                              Local Web page: server, form inputs, run summary,
                                      run folders, and assets (app.js, style.css)
```

`highway_env` uses an underscore so it is a valid Python package name. The Python
flow is `run.run(UserConfig) -> OptimGenerator.run()`. The generator assembles
its translators, optimizer, simulator, and evaluator. Its optimization loop and
the adapter's physics loop have separate owners. Saving and playback belong at
the outer user-workflow boundary.

## Run Bayesian optimization

Install the optional dependencies with `uv sync --locked --extra bo`. Use the
existing Python entry point to search from a concrete base scenario.

```python
from dataclasses import replace

from cutin.config import EvaluationConfig, GenerationConfig, InterfaceConfig, UserConfig
from cutin.interfaces.web.inputs import default_scenario, default_simulation
from cutin.run import run_search

base = replace(default_scenario(), duration_s=14)
report = run_search(UserConfig(
    generation=GenerationConfig(
        base_scenario=base,
        bounds=((2, 2.5), (11, 20), (21, 24.5), (28, 40)),
        n_initial=2,
        max_attempts=16,
    ),
    simulation=default_simulation(),
    evaluation=EvaluationConfig(),
    interface=InterfaceConfig(),
))

print(f"Scored: {len(report.scored)}/{len(report.attempts)}")
print(f"Collisions: {len(report.collisions)}, unscored: {len(report.unscored)}")
for attempt in report.collisions:
    print(attempt.number, attempt.evaluation.collision_roles,
          attempt.ag_score_s, attempt.evaluation.robustness.unavailable_reasons)
for attempt in report.near_miss_candidates[:3]:
    cutin = attempt.evaluation.pairs[1]
    print(attempt.number, cutin.min_ttc_s, cutin.min_gap_m)
```

The generator makes up to `max_attempts` proposals (default 100) and switches
from random sampling to GP/EI after `n_initial` scored runs (default 30). BO
minimizes the evaluator's existing `score_s`. Explicit `EvaluationConfig`
targets take precedence over the selected aggressiveness level. Every attempt
keeps its simulation record and evaluation in `report.attempts`. Only attempts
with a finite score update BO. `report.collisions` includes collisions with or
without a score, and `report.unscored` includes all attempts without a finite
score. These views can overlap.

`report.near_miss_candidates` ranks collision-free attempts with a valid
ego–cut-in TTC by lowest TTC, using the minimum gap to break ties. This view
also includes attempts with a valid TTC but missing LCT. If your experiment
requires meeting both aggressiveness limits, filter to candidates with
`attempt.ag_score_s is not None and attempt.ag_score_s < 0`.
`report.scored` is ordered by lowest Ag score. The original `run(config)` API
returns just those scored simulation records in the same order.

A broad search may exhaust its attempt budget before collecting enough scores
for GP/EI. The example narrows the search to exercise the feedback loop on the
bundled scenario. Use a base scene that accommodates the requested bounds. See
the [BO component guide](docs/BO_OPTIMIZER.md) for the parameter order and
experimental defaults.

## Run a concrete scenario

The direct API is:

```python
adapter = HighwayEnvAdapter(simulation_config)
record = adapter.run(scenario_config)
```

See [examples/run_simulation.py](examples/run_simulation.py) for a complete runnable
construction, with no placeholder inputs:

```sh
uv run --locked python examples/run_simulation.py > /tmp/cutin-record.json
```

The example emits a headless 12-second episode: three native vehicles on three
straight lanes, a 2-second warmup, a gap-triggered merge, and native IDM following.
The adapter creates fresh road/vehicle/controller state per call and does not
render or write files. The example explicitly serializes `dataclasses.asdict(record)`;
`json.loads` reloads ordinary data, not a typed record or live simulator checkpoint.

### Scenario and execution inputs

`core/scenario.py` contains `RoadConfig`, `InitialVehicleState`, and `ScenarioConfig`.
Initial vehicle x is its world-coordinate centre; lane determines y and initial
heading is zero. Relative offsets/percentages must be resolved before simulation.
Ego/front initial speeds and desired IDM cruise speeds remain independent. Cut-in
initial speed is its target until FOLLOW. Cut-in targets ego's initial lane.

`SimulationConfig` holds backend and fixed physics/control rates. The current
concrete adapter is selected explicitly and executes highway-env; backend routing
for the generator is not implemented. Physics Hz must be an integer multiple of
controller Hz. The horizon ends at the first physics tick at or beyond `duration_s`.

### Record semantics

`core/record.py` contains `VehicleState`, `Frame`, and `ScenarioRecord`:

- Frames include tick zero, every physics tick, and the terminal frame. Time is
  `tick / record.simulation.physics_hz`.
- States include actual dimensions, heading, speed, and backend collision flags.
- Action fields describe the interval ending at that frame. They are None at
  tick zero, and otherwise reflect the backend action used during the step.
- Cut-in phase is observed after stepping. Completion can be recorded before the
  next control decision, so the first FOLLOW frame may still contain MERGE actions.
- The record carries scenario/execution settings, backend/controller versions, and
  actual prepare/merge start/completion times. Unobserved events are None.
- Current termination reasons are `horizon` and `collision`; no metric assessment
  is implied. An unfinished maneuver remains unfinished at the horizon.

There is no generic input validation, error recovery, or road-exit assessment in
this slice; scenes are assumed to fit the finite road, and backend exceptions
propagate. The record contains motion and event data. Repeated execution is
tested in the same code/dependency environment; cross-version/platform bitwise
identity is not promised. Record-based playback has not been implemented yet.

## Evaluate a record

```python
from cutin.config import EvaluationConfig
from cutin.evaluation.evaluator import Evaluator

result = Evaluator(EvaluationConfig()).evaluate(record)
```

`result.pairs` gives minimum longitudinal bumper gap and minimum TTC for ego–front
and ego–cut-in over the recorded episode, along with the ticks at which they
occurred. TTC is available when the vehicles' lateral bounds overlap and they
have a positive longitudinal gap and closing speed. LCT (`result.lane_change_time_s`)
is the elapsed time from simulation start to observed merge onset. The separate
`result.lane_change_duration_s` measures onset to completion. A merge that starts
but never completes still has an LCT. Unavailable values are `None`. Collision flags,
first collision ticks, and the roles flagged at the first collision come from
the recorded vehicle states.

Each pair's `ttc_unavailable_counts` shows how many recorded frames were excluded
from TTC, grouped by the first applicable reason: `no_lateral_overlap`,
`nonpositive_gap`, `not_closing`, or `invalid_ttc` for an unrepresentable TTC or
closing speed. Counts are also included in Web runs under **Recorded metrics and
provenance** and in `metrics.json`.

The evaluator supports five experimental aggressiveness levels. The default is
**5**. To meet a level, both measured values must be strictly below its limits.

| Aggressiveness | Minimum ego–cut-in TTC upper limit (s) | Merge-onset LCT upper limit (s) |
| --- | ---: | ---: |
| 1 | 11.2 | 5.2 |
| 2 | 8.0 | 4.1 |
| 3 | 4.9 | 3.8 |
| 4 | 3.0 | 3.4 |
| 5 | 2.0 | 2.2 |

The onset limits were fitted with a two-second warmup on 600 simulations, using
the 270 completed, collision-free merges with valid TTC. The TTC limits were
held fixed. The fit used 0.1-second onset increments to target approximate pass
rates of 65%, 50%, 35%, 20%, and 10% among eligible runs. A separate 400-simulation
batch had 197 eligible records, of which 128, 105, 79, 52, and 25 met levels 1
through 5 respectively. Compare onset scores under comparable warmup settings
because LCT includes warmup.

Edit the translator to tune the profiles. For a one-off experiment, pass a
`RobustnessTargets` instance with your chosen limits directly to `EvaluationConfig`.
[Aggressiveness translator](src/cutin/generation/optim/translators/aggressiveness.py)

```python
from cutin.config import EvaluationConfig, GenerationConfig
from cutin.generation.optim.translators.aggressiveness import AggressivenessTranslator

targets = AggressivenessTranslator().translate(GenerationConfig().aggressiveness)
result = Evaluator(EvaluationConfig(robustness_targets=targets)).evaluate(record)
```

`result.robustness` contains the two measured-minus-target margins and `score_s`,
their maximum. The TTC margin uses the ego–cut-in pair, and the LCT margin uses
the observed merge start time. A negative score meets
both strict upper limits, zero marks their boundary, and a positive score means
at least one limit was exceeded. If either measurement is unavailable, the score
is `None` and the result includes the reason and any available margin. Collision
status is reported separately. Target compliance describes aggressiveness.

## Controller slice

`IDMConfig` and `CutInConfig` live in `src/cutin/config.py`. `IDMController` wraps an
existing native `IDMVehicle`, applies parameters per instance, and disables MOBIL.
Its defaults are illustrative, not safety-calibrated. Native IDM also observes
lane speed limits, so road settings must agree with the requested cruise speeds.

`CutInController` uses an existing native `IDMVehicle` and an ego reference on the
same straight, parallel-lane road:

- WARMUP: keep the source lane and track the initial speed for 2 seconds by default.
- PREPARE: on each control tick after warmup, start the merge when the cut-in rear
  bumper is ahead of the ego front bumper and the gap is at or below
  `target_gap_m + trigger_tolerance_m`. This includes the first control tick after
  warmup. Until both conditions hold, maintain the initial speed in PREPARE.
- MERGE: track a quintic lateral reference while keeping the initial speed target.
- FOLLOW: after the reference ends and the actual lateral position/heading meet
  completion tolerances, delegate to native IDM on the destination lane, using
  the separately configured `follow` settings. The vehicle is never replaced.

The controller exposes phase and preparation/merge start/completion times for the
record model. The observed merge duration can differ from the reference duration.
Collided vehicles do not transition to a successful completion.

All cut-in state transitions live in `update_phase()`. `act()` calls it with
`control_tick=True`, then dispatches actions by phase. The adapter advances
`Road.step()` once per physics tick and calls `update_phase(time_s)` with the
default `control_tick=False` to record completion without initiating a maneuver
between control decisions. It must not additionally call `Road.act()`, which
would overwrite custom actions. FOLLOW commands start on the next control tick
after observed completion.

`HighwayEnvAdapter.run()` uses this scheduling directly and copies backend values
into plain record data. The controller tests also exercise it without the adapter,
so policy behavior and record capture can be tested separately.

## Run the Web page

```sh
uv sync --locked
uv run --locked cutin web --port 8000 --runs-directory runs
```

Open http://127.0.0.1:8000. The page runs the default scenario on load and shows it
under "Demo Run" (kept in memory, never saved). "Run and save" writes a run folder
`runs/<date-time>-<name>/` holding `record.json` (the full `ScenarioRecord`) and
`metrics.json` (the evaluation summary, including merge-onset LCT, observed merge
duration, and robustness). Web runs use the default aggressiveness level and
save its thresholds, margins, and any reason the score is unavailable. Saved runs
with older duration-based scores replay with those scores marked as legacy.
Older runs without scoring data display "not scored". The page lists only runs
from the current browser session.

The archived MVP notes remain in `docs/mvp/` ([README](docs/mvp/README.md),
[design](docs/mvp/DESIGN.md), [handover](docs/mvp/HANDOVER.md),
[plan](docs/mvp/PLAN.md)) for history only; the MVP code has been removed.

## Checks

```sh
uv run --locked pytest -q
uv run --locked ruff check .
uv run --locked ruff format --check .
uv build
```

No new dependencies are required.

## License

[MIT](LICENSE). Dependencies retain their own licenses. Empirical falsification
and specification satisfaction are not proofs of general safety.
