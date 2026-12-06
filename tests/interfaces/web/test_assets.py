"""Browser-side helpers, run in Node when available (Chromium smoke covers the rest)."""

import shutil
import subprocess
from pathlib import Path

import pytest

ASSET = Path(__file__).resolve().parents[3] / "src/cutin/interfaces/web/assets/app.js"
PRELUDE = """
import fs from 'node:fs'; import assert from 'node:assert/strict';
const text = fs.readFileSync(process.argv[1], 'utf8');
const source = 'data:text/javascript;base64,' + Buffer.from(text).toString('base64');
const app = await import(source);
"""


def run_node(body: str) -> None:
    node = shutil.which("node")
    if node is None:
        pytest.skip("Node is optional; use the Chromium smoke script instead")
    subprocess.run(
        [node, "--input-type=module", "-e", PRELUDE + body, str(ASSET)], check=True
    )


def test_replay_helpers_select_samples_and_preserve_null_semantics():
    run_node(
        r"""
const {frameIndex, quantity, validateReplay} = app;
assert.equal(frameIndex(0, 30, 301), 0);
assert.equal(frameIndex(2, 30, 301), 60);
assert.equal(frameIndex(100, 30, 301), 300);
assert.equal(quantity(null, 's'), 'n/a');
const vehicle = x => ({x_m: x, y_m: 4, heading_rad: 0, speed_mps: 25,
  length_m: 5, width_m: 2, collided: false});
const data = {
  record: {simulation: {physics_hz: 30}, termination_reason: 'horizon',
    scenario: {}, frames: [{tick: 0, ego: vehicle(0), front: vehicle(50),
      cutin: vehicle(20), cutin_phase: 'warmup'}]},
  metrics: {physics_hz: 30, termination_reason: 'horizon', pairs: []},
};
const replay = validateReplay(data);
assert.equal(replay.hz, 30);
assert.deepEqual(replay.log.entries[0].snapshot.vehicles.map(v => v.role),
  ['ego', 'front', 'cut_in']);
data.record.frames[0].tick = 1;
assert.throws(() => validateReplay(data));
"""
    )


def test_figures_show_ttc_lct_and_score_with_their_limits():
    run_node(
        r"""
const {figures, detailText} = app;
const pairs = [{other_role: 'front', min_ttc_s: null},
  {other_role: 'cut_in', min_ttc_s: 1.234}];
const metrics = {
  summary_version: 'web-ttc-lct-floors-v11', pairs, lane_change_time_s: 2.4,
  lane_change_duration_s: 2.4,
  planned_lane_change_duration_s: 2.5, ego_collision: false,
  cut_in: {merge_start_time_s: 3.5, merge_completion_time_s: 5.5},
  robustness: {aggressiveness: 5, measured_level: 5, score_s: 1.234,
    ttc_margin_s: 1.234, lct_margin_s: 2.4, unavailable_reasons: [],
    targets: {ttc_lower_s: 0, lct_lower_s: 0}},
};
let shown = figures(metrics);
assert.equal(shown.ttc.value, '1.234 s');
assert.match(shown.ttc.note, /limit at least 0 s · margin \+1\.23 s/);
assert.equal(shown.lct.label, 'LCT (duration)');
assert.equal(shown.lct.value, '2.400 s');
assert.match(shown.lct.note, /limit at least 0 s · margin \+2\.40 s/);
assert.match(shown.lct.note, /planned 2\.500 s/);
assert.equal(shown.score.value, '1.234 s');
assert.match(shown.score.note, /inside both limits · target Ag 5, measured Ag 5/);
const oldTargets = {ttc_upper_s: 2, lct_upper_s: 2.2};
const v8 = {...metrics, summary_version: 'web-lct-duration-v8',
  robustness: {...metrics.robustness, targets: oldTargets, score_s: 0.766}};
assert.equal(figures(v8).score.label, 'Legacy robustness score');
assert.match(figures(v8).score.note, /inside at least one limit/);
const v7 = {...metrics, summary_version: 'web-lct-duration-v7',
  robustness: {...metrics.robustness, targets: oldTargets, score_s: 0.2}};
assert.equal(figures(v7).score.label, 'Legacy robustness score');
assert.match(figures(v7).score.note, /inside both limits/);
const v10 = {...metrics, summary_version: 'web-ttc-floor-v10',
  robustness: {...metrics.robustness, targets: {ttc_lower_s: 2, lct_upper_s: 2.2}}};
assert.match(figures(v10).ttc.note, /at least 2 s/);
assert.match(figures(v10).lct.note, /at most 2\.2 s/);
metrics.robustness.score_s = 0;
assert.match(figures(metrics).score.note, /on a limit \(not eligible\)/);
metrics.robustness.score_s = -0.4;
assert.match(figures(metrics).score.note, /outside a limit/);
// Missing measurements stay "n/a" with the reason, never zero.
metrics.pairs = [{other_role: 'cut_in', min_ttc_s: null}];
metrics.lane_change_time_s = null;
metrics.robustness.score_s = null;
metrics.robustness.measured_level = null;
metrics.robustness.unavailable_reasons = ['no_valid_cutin_ttc', 'merge_not_started'];
shown = figures(metrics);
assert.equal(shown.ttc.value, 'n/a');
assert.match(shown.ttc.note, /no valid TTC/);
assert.equal(shown.lct.value, 'n/a');
assert.match(shown.lct.note, /merge never started/);
assert.equal(shown.score.value, 'n/a');
assert.match(shown.score.note, /no valid TTC.*merge never started/);
// Unscored and legacy summaries.
delete metrics.robustness;
assert.equal(figures(metrics).score.note, 'not scored');
const legacy = {summary_version: 'web-longitudinal-v3', pairs, lane_change_time_s: 3.5,
  lane_change_duration_s: 2, robustness: {aggressiveness: 5, score_s: 0,
  unavailable_reasons: []}, cut_in: {}};
shown = figures(legacy);
assert.equal(shown.lct.label, 'LCT (merge start, legacy)');
assert.match(shown.lct.note, /Merge duration 2\.000 s/);
assert.equal(shown.score.label, 'Legacy robustness score');
legacy.summary_version = 'web-lct-onset-v5';
assert.equal(figures(legacy).lct.label, 'LCT (merge start, legacy)');
assert.equal(figures(legacy).lct.value, '3.500 s');
legacy.summary_version = 'web-lct-duration-v4';
assert.equal(figures(legacy).lct.label, 'LCT (duration, legacy)');
legacy.summary_version = 'web-lct-duration-v6';
legacy.lane_change_time_s = 2;
legacy.robustness.score_s = -0.2;
assert.equal(figures(legacy).lct.label, 'LCT (duration)');
assert.equal(figures(legacy).score.label, 'Legacy robustness score');
assert.match(figures(legacy).score.note, /inside both limits/);
const older = {summary_version: 'web-longitudinal-v2', pairs,
  cut_in: {merge_start_time_s: 3.5, merge_completion_time_s: 5.5}};
assert.equal(figures(older).lct.value, '2.000 s');
// The caption keeps termination, collision and warning facts.
const hit = {ego_collision: true, ttc_warning: true, gap_warning: false};
const detail = detailText(hit, 'collision');
assert.match(detail, /Termination: collision · ego collision: yes · warning: TTC/);
"""
    )


def test_scenario_seed_is_a_fresh_whole_number():
    run_node(
        r"""
const {randomSeed} = app;
assert.equal(randomSeed(() => 0), 0);
assert.equal(randomSeed(() => 0.9999999), 999999);
assert.equal(randomSeed(() => 0.5), 500000);
const seeds = new Set(Array.from({length: 50}, () => randomSeed()));
assert(seeds.size > 40);
for (const seed of seeds) assert(Number.isInteger(seed) && seed >= 0 && seed < 1000000);
"""
    )


def test_position_feedback_explains_pairs_and_skips_adjacent_lanes():
    run_node(
        r"""
const {initialPositionIssues} = app;
const vehicle = {length_m: 5, width_m: 2};
const scene = {road: {length_m: 2000, lane_width_m: 4},
  ego: {x_m: 50, lane: 1}, front: {x_m: 55.05, lane: 1}, cutin: {x_m: 50, lane: 0}};
let issues = initialPositionIssues(scene, vehicle);
assert.equal(issues.length, 1);
assert.match(issues[0].message, /ego\/front.*5.05.*5.100/);
assert.deepEqual(issues[0].paths, ['scenario.ego.x_m', 'scenario.front.x_m']);
scene.front.x_m = 55.1;
assert.equal(initialPositionIssues(scene, vehicle).length, 0);
scene.ego.x_m = 100; scene.front.x_m = 105.1;
assert.equal(initialPositionIssues(scene, vehicle).length, 0);
scene.front.x_m = 40;
assert(initialPositionIssues(scene, vehicle).some(i => i.message.includes('ahead')));
scene.ego.x_m = 1;
assert(initialPositionIssues(scene, vehicle)
  .some(i => i.message.includes('full vehicle')));
"""
    )


def test_slider_hints_do_not_transform_numeric_values():
    run_node(
        """
const {sliderHint} = app;
assert.equal(sliderHint(25, 25, 0, 40, 0.1), '');
assert.equal(sliderHint(NaN, 25, 0, 40, 0.1), '');
assert.match(sliderHint(26.425, 26.4, 0, 40, 0.1), /Exact number retained/);
assert.match(sliderHint(1234.125, 200, 2.5, 200, 0.5), /2.5–200/);
"""
    )


def test_lane_phase_tracks_world_motion_and_wraps():
    run_node(
        """
const {laneDashOffset} = app;
const period = 32;
for (const camera of [0, 1.5, 100, -3]) {
  const offset = laneDashOffset(camera, 8, 0);
  assert(offset >= 0 && offset < period);
  assert.equal(laneDashOffset(camera + period / 8, 8, 0), offset);
}
"""
    )


def test_optimization_text_helpers():
    run_node(
        r"""
const {levelText, rangesText, progressText, levelSummary, searchText} = app;
const levels = [
  {level: 3, ttc_lower_s: 3, lct_lower_s: 3.1},
  {level: 4, ttc_lower_s: 2, lct_lower_s: 2.8},
  {level: 5, ttc_lower_s: 0, lct_lower_s: 0},
];
assert.match(levelText(3, levels), /Ag 3.*TTC > 3 s.*duration > 3\.1 s/);
assert.match(levelText(5, levels), /TTC > 0 s and < 2 s/);
assert.equal(levelText(9, levels), '');
const parameters = [
  {name: 'target_gap_m', low: 2, high: 20},
  {name: 'initial_relative_distance_m', low: 0, high: 40},
];
const ranges = rangesText(parameters);
assert.match(ranges, /merge trigger gap 2–20 m/);
assert.match(ranges, /start offset ahead of ego 0–40 m/);
assert.equal(rangesText([]), '');
const job = {completed: 7, total: 100, best_score_s: null, in_level: 0, collisions: 2,
  requested_level: 4, levels: {'5': 2, none: 5}};
assert.match(progressText(job), /Simulation 7 of 100 · no qualifying run yet/);
assert.match(progressText(job), /0 in measured Ag 4 \(collision-free\) · 2 collisions/);
job.best_score_s = 0.123;
assert.match(progressText(job), /best score 0\.12 s/);
assert.equal(levelSummary(job), 'level 5: 2, unclassified: 5');
assert.equal(levelSummary({levels: {}}), 'no simulations finished');
assert.equal(searchText({}), '');
const search = {rank: 1, kept: 3, attempt: 37, attempts: 100, score_s: 0.5,
  requested_level: 5, parameters: {lane_change_duration_s: 2.5, target_gap_m: 9.04,
  cutin_speed_mps: 20, cutin_offset_m: 31}};
const shown = searchText({summary_version: 'web-ttc-lct-floors-v11', search});
assert.match(shown, /result 1 of 3 \(target Ag 5\) · simulation 37 of 100/);
assert.match(shown, /robustness 0\.500 s · planned merge duration 2\.50 s/);
delete search.score_s;
search.matching_loss = 0.75;
assert.match(searchText({search}), /legacy matching loss 0\.750/);
"""
    )
