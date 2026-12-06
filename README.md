# Cut-in scenario generator

A course project for risky cut-in scenario generation using STL/robustness-based
falsification and Bayesian optimization. The framework lives in `src/cutin/` and is under development.

See [DEVELOPMENT_PLAN.md](DEVELOPMENT_PLAN.md) for component work blocks,
shared-interface decisions, and the next integration milestones.

## Status

- `src/cutin/`: concrete scenario/record models, native IDM, four-phase cut-in,
  the headless highway-env adapter, and basic trajectory evaluation are implemented.
  The generator searches with signed robustness on observed TTC and lane-change
  duration and keeps collision-free scenarios in the requested measured level.
  The CLI serves the local Web page with `cutin web`.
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
report = run_search(
    UserConfig(
        generation=GenerationConfig(
            base_scenario=base,
            bounds=((2, 2.5), (11, 20), (21, 24.5), (28, 40)),
            n_initial=2,
            max_attempts=16,
        ),
        simulation=default_simulation(),
        evaluation=EvaluationConfig(),
        interface=InterfaceConfig(),
    )
)

print(f"Scored: {len(report.scored)}/{len(report.attempts)}")
print(f"Collisions: {len(report.collisions)}, unscored: {len(report.unscored)}")
print(f"Selected: {len(report.selection.records)}/{report.selection.top_k}")
if report.selection.note:
    print(report.selection.note)
for attempt in report.collisions:
    print(
        attempt.number,
        attempt.evaluation.collision_roles,
        attempt.score_s,
        attempt.evaluation.robustness.unavailable_reasons,
    )
for attempt in report.near_miss_candidates[:3]:
    cutin = attempt.evaluation.pairs[1]
    print(attempt.number, cutin.min_ttc_s, cutin.min_gap_m)
```

The generator makes up to `max_attempts` proposals (default 100) and switches
from random sampling to GP/EI after `n_initial` finite scores (default 30).
BO minimizes the robustness score among eligible scenarios. Scored runs that
collide, reach or violate a limit, or fall outside the requested measured level
get a higher objective than eligible runs. Explicit `EvaluationConfig`
targets can change the scoring limits for Python callers, but do not change
measured levels. Every attempt keeps its simulation record and evaluation in
`report.attempts`. Attempts without a finite score are skipped by the GP and
appear in `report.unscored`. Collisions appear in `report.collisions`.

`report.selection` keeps up to `top_k` unique collision-free scenarios (default
5) with a strictly positive score and a measured level equal to the requested
level, from lowest score to highest. Other TTC bands are excluded even if their
score against the requested limits is positive. If fewer than `top_k`
qualify, `selection.note` reports the shortfall.
`run(config)` returns that selection. `report.scored` orders all finite scores.

`report.near_miss_candidates` ranks collision-free attempts with a valid
ego–cut-in TTC by lowest TTC, using the minimum gap to break ties. This view
also includes attempts with a valid TTC but missing LCT.

By default, Web and Python use `SearchSpaceTranslator` to couple initial
cut-in speed and offset. It estimates when the bumper gap reaches the trigger
using the initial speed difference, starting at the first control tick after
warmup and leaving time for the planned merge. The default samples planned
merge durations near and above the selected LCT floor. The actual trajectory
determines whether a merge starts, completes, and receives a score.

The Python example uses explicit physical bounds. Providing `bounds` preserves
the fourth coordinate as initial offset in metres. When a coupled window cannot
be formed, the default uses independent bounds. See the
[BO component guide](docs/BO_OPTIMIZER.md) for the parameter order and outer bounds.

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
straight lanes, zero warmup, a gap-triggered merge, and native IDM following.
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
have a positive longitudinal gap and closing speed. LCT (`result.lane_change_time_s`,
also `result.lane_change_duration_s`) is the observed merge completion time minus
the observed start time. `result.merge_start_time_s` separately reports onset
relative to simulation start. Unfinished merges have no LCT. The planned reference
duration stays on the cut-in controller. Unavailable measurements are `None`.
Collision flags, first collision ticks, and collision roles come from the record.

Each pair's `ttc_unavailable_counts` shows how many recorded frames were excluded
from TTC, grouped by the first applicable reason: `no_lateral_overlap`,
`nonpositive_gap`, `not_closing`, or `invalid_ttc` for an unrepresentable TTC or
closing speed. Counts are also included in Web runs under **Recorded metrics and
provenance** and in `metrics.json`.

The evaluator supports five aggressiveness levels. The default target is **5**.
The measured level uses the minimum ego–cut-in TTC band and its observed
lane-change duration floor. A missing measurement, a nonpositive TTC, or an
LCT below the matching band's floor leaves the run unclassified.

| Level | Minimum ego–cut-in TTC band (s) | Observed LCT floor (s) |
| --- | --- | ---: |
| 1 | `[8.0, ∞)` | 3.7 |
| 2 | `[4.9, 8.0)` | 3.4 |
| 3 | `[3.0, 4.9)` | 3.1 |
| 4 | `[2.0, 3.0)` | 2.8 |
| 5 | `(0.0, 2.0)` | 0.0 |

These floors shift the historical TTC and observed-duration upper thresholds
from commit `0c28986` by one level and add zero for Ag 5. They are experimental,
not safety-calibrated. For a one-off robustness experiment, pass
a `RobustnessTargets` instance with your chosen limits directly to
`EvaluationConfig`. That override does not reclassify the measured level.
If migrating from upper-limit scoring, update the keyword arguments to
`ttc_lower_s` and `lct_lower_s` and choose lower thresholds for the new semantics.
[Aggressiveness translator](src/cutin/generation/optim/translators/aggressiveness.py)

```python
from cutin.config import EvaluationConfig, GenerationConfig
from cutin.generation.optim.translators.aggressiveness import AggressivenessTranslator

targets = AggressivenessTranslator().translate(GenerationConfig().aggressiveness)
result = Evaluator(EvaluationConfig(robustness_targets=targets)).evaluate(record)
```

`result.robustness` contains `ttc_margin_s = observed_min_ttc - ttc_lower_s`,
`lct_margin_s = observed_lct - lct_lower_s`, and `score_s`, the smaller margin.
A positive score means both TTC and LCT are strictly above their floors. Search
excludes zero even if the run is in the measured level. A negative score means
at least one limit was violated. If either measurement is
unavailable, the score is `None` and the result includes the reason and any
available margin. Collision status is reported separately.

## Controller slice

`IDMConfig` and `CutInConfig` live in `src/cutin/config.py`. `IDMController` wraps an
existing native `IDMVehicle`, applies parameters per instance, and disables MOBIL.
Its defaults are illustrative, not safety-calibrated. Native IDM also observes
lane speed limits, so road settings must agree with the requested cruise speeds.

`CutInController` uses an existing native `IDMVehicle` and an ego reference on the
same straight, parallel-lane road:

- WARMUP: keep the source lane and track the initial speed until `warmup_s` ends.
  With the default `0 s`, the first control tick can start the merge.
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
uv sync --locked --extra bo
uv run --locked --extra bo cutin web --port 8000 --runs-directory runs
```

Open http://127.0.0.1:8000. On load the page runs the default scenario once and
shows it under "Demo Run" (kept in memory, never saved).

"Next scenario" takes the ego and front starting conditions, an **aggressiveness
level** (1 mildest to 5 most aggressive), how many scenarios to keep, and the
search budget under Advanced. **Optimize and save** starts a background search
with the Bayesian optimizer. It varies the cut-in car's start offset, speed,
merge trigger gap and planned duration using the translated search space. The page
shows progress and has a Cancel button. When it finishes, the best collision-free
scenarios that meet the requested limits are written to
`runs/<date-time>-<name>-<rank>/` (`record.json` and `metrics.json`, which also
holds the optimizer result and its parameters) and result 1 loads into Demo Run.
The others are in its dropdown, which lists only this browser session's runs. If no
scenario matches the requested measured level, the page reports the observed
levels and keeps the loaded replay. The page marks scores saved under older definitions as
legacy.

The Web loop repeats the one in `OptimGenerator.search()` so it can report progress
and cancel; proposal, scoring and selection come from the same framework code.
Without the `bo` extra the page still starts, but Optimize is disabled.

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
