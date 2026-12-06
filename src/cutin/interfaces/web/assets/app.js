// Replay selects stored snapshots only. It never integrates vehicle dynamics.
const LANE_DASH = [18, 14];
const LANE_COUNT = 3;  // The scene is fixed: three parallel lanes.
export function frameIndex(seconds, hz, count) {
  return Math.max(0, Math.min(count - 1, Math.floor(seconds * hz)));
}
export function laneDashOffset(cameraX, scale, startX) {
  // Pattern is anchored at world x=0, including when the road start is clipped.
  const period = LANE_DASH[0] + LANE_DASH[1];
  return ((cameraX * scale + startX) % period + period) % period;
}
export function sliderHint(value, sliderValue, low, high, step) {
  if (!Number.isFinite(value) || value === sliderValue) return '';
  return `Exact number retained; slider ${low}–${high}, step ${step}.`;
}
export const ROLES = ['ego', 'front', 'cutin'];
const label = role => role === 'cutin' ? 'cut_in' : role;  // Name shown in the page.
export function initialPositionIssues(scenario, vehicle, clearance = 0.1) {
  const issues = [], roles = ROLES;
  const length = vehicle.length_m, width = vehicle.width_m;
  const required = length + clearance;
  roles.forEach(role => {
    const x = scenario[role].x_m;
    if (Number.isFinite(x) && (x < length / 2 || x > scenario.road.length_m - length / 2)) {
      issues.push({paths: [`scenario.${role}.x_m`], message: `${label(role)}: center x ${x.toFixed(3)} m must be within ${(length / 2).toFixed(3)}–${(scenario.road.length_m - length / 2).toFixed(3)} m so the full vehicle stays on the road.`});
    }
  });
  const ego = scenario.ego.x_m, front = scenario.front.x_m;
  if (Number.isFinite(ego) && Number.isFinite(front) && front <= ego) {
    issues.push({paths: ['scenario.ego.x_m', 'scenario.front.x_m'], message: `Front must be ahead of ego: front x ${front.toFixed(3)} m, ego x ${ego.toFixed(3)} m.`});
  }
  roles.forEach((a, index) => roles.slice(index + 1).forEach(b => {
    const first = scenario[a], second = scenario[b];
    const distance = Math.abs(first.x_m - second.x_m);
    if (Number.isFinite(distance) && Math.abs(first.lane - second.lane) * scenario.road.lane_width_m <= width && distance + 1e-9 < required) {
      issues.push({paths: [`scenario.${a}.x_m`, `scenario.${b}.x_m`], message: `${label(a)}/${label(b)}: center separation ${Number(distance.toFixed(9))} m; require at least ${required.toFixed(3)} m (vehicle length ${length.toFixed(3)} m + clearance ${clearance.toFixed(3)} m). Move these vehicles farther apart.`});
    }
  }));
  return issues;
}
export function quantity(value, unit) {
  return value === null ? 'n/a' : `${value.toFixed(3)} ${unit}`;
}
export function randomSeed(random = Math.random) {
  return Math.floor(random() * 1000000);  // 0..999999: a whole number the form accepts.
}
const REASONS = {
  no_valid_cutin_ttc: 'no valid TTC (the cars never closed in)',
  merge_not_started: 'the merge never started',
  merge_not_completed: 'the merge did not finish',
  invalid_merge_start_time: 'invalid merge start time',
  invalid_merge_completion_time: 'invalid merge completion time',
  lct_unavailable: 'no lane-change time',
};
const reasonText = reasons => (reasons || []).map(reason => REASONS[reason] || reason.replaceAll('_', ' '));
export function figures(metrics) {
  // The three headline numbers of a run, each with the limit it is compared with.
  const {pairs, lane_change_time_s, lane_change_duration_s, planned_lane_change_duration_s, robustness, summary_version, cut_in} = metrics;
  const current = summary_version === 'web-ttc-lct-floors-v11';
  const ttcFloor = current || summary_version === 'web-ttc-floor-v10';
  const maxScore = summary_version === 'web-lct-duration-v8';
  const inclusive = ttcFloor || maxScore || ['web-lct-duration-v7', 'web-lct-duration-v9'].includes(summary_version);
  const hasDuration = inclusive || summary_version === 'web-lct-duration-v6';
  const legacyOnset = summary_version === 'web-longitudinal-v3' || summary_version === 'web-lct-onset-v5';
  const cutin = (pairs || []).find(pair => pair.other_role === 'cut_in');
  const reasons = reasonText(robustness?.unavailable_reasons);
  const targets = robustness?.targets;
  const margin = value => value === null || value === undefined ? '' : ` · margin ${value >= 0 ? '+' : ''}${value.toFixed(2)} s`;
  const unavailable = key => reasons.find(text => key.test(text));
  let lct = lane_change_time_s ?? null, lctLabel = 'LCT (duration)', lctNote;
  if (!hasDuration) {  // Older summaries stored the merge start (or a duration) under other names.
    if (legacyOnset) lctLabel = 'LCT (merge start, legacy)';
    else if (summary_version === 'web-lct-duration-v4') lctLabel = 'LCT (duration, legacy)';
    else lctLabel = 'LCT (legacy)';
    const start = cut_in?.merge_start_time_s ?? null, end = cut_in?.merge_completion_time_s ?? null;
    if (!legacyOnset && lct === null && Number.isFinite(start) && Number.isFinite(end) && end > start) lct = end - start;
    lctNote = legacyOnset ? `Merge duration ${quantity(lane_change_duration_s ?? null, 's')}` : 'Saved before the current scoring';
  } else if (lct === null) {
    lctNote = unavailable(/merge/i) || 'no lane-change time';
  } else {
    const lctLimit = targets && (current ? `at least ${targets.lct_lower_s}` : `${inclusive ? 'at most' : 'under'} ${targets.lct_upper_s}`);
    const limit = lctLimit ? `limit ${lctLimit} s${margin(robustness.lct_margin_s)} · ` : '';
    lctNote = `${limit}planned ${quantity(planned_lane_change_duration_s ?? null, 's')}`;
  }
  const ttc = cutin?.min_ttc_s ?? null;
  const ttcLimit = targets && (ttcFloor ? `at least ${targets.ttc_lower_s}` : `${inclusive ? 'at most' : 'under'} ${targets.ttc_upper_s}`);
  const ttcNote = ttc === null ? (unavailable(/TTC/) || 'no valid TTC') : (ttcLimit ? `limit ${ttcLimit} s${margin(robustness.ttc_margin_s)}` : '');
  const score = robustness?.score_s ?? null;
  let scoreNote;
  if (!robustness) scoreNote = 'not scored';
  else if (score === null) scoreNote = reasons.length ? reasons.join(', ') : 'not available';
  else {
    const inside = inclusive ? score > 0 : score < 0;
    const status = score === 0 ? (current ? 'on a limit (not eligible)' : 'on a limit') : inside
      ? (maxScore ? 'inside at least one limit' : 'inside both limits')
      : (maxScore ? 'outside both limits' : 'outside a limit');
    scoreNote = `${status} · target Ag ${robustness.aggressiveness}${robustness.measured_level == null ? '' : `, measured Ag ${robustness.measured_level}`}`;
  }
  return {
    ttc: {value: quantity(ttc, 's'), note: ttcNote},
    lct: {label: lctLabel, value: quantity(lct, 's'), note: lctNote},
    score: {label: current || !robustness ? 'Robustness score' : 'Legacy robustness score', value: robustness ? quantity(score, 's') : 'n/a', note: scoreNote},
  };
}
export function detailText(metrics, termination) {
  const parts = [`Termination: ${termination}`, `ego collision: ${metrics.ego_collision ? 'yes' : 'no'}`];
  if (metrics.ttc_warning || metrics.gap_warning) parts.push(`warning: ${[metrics.gap_warning && 'gap', metrics.ttc_warning && 'TTC'].filter(Boolean).join(' and ')}`);
  const search = searchText(metrics);
  if (search) parts.push(search);
  return parts.join(' · ');
}
export function levelText(level, levels) {
  const targets = levels?.find(item => item.level === level);
  if (!targets) return '';
  const ceiling = levels.find(item => item.level === level - 1)?.ttc_lower_s;
  const band = `TTC > ${targets.ttc_lower_s} s${ceiling == null ? '' : ` and < ${ceiling} s`}`;
  return `Ag ${level} search requires minimum ${band} and observed lane-change duration > ${targets.lct_lower_s} s. Collision-free results are ordered by smallest positive robustness score.`;
}
export function rangesText(parameters) {
  if (!parameters?.length) return '';
  const names = {lane_change_duration_s: ['merge duration', 's'], target_gap_m: ['merge trigger gap', 'm'], initial_speed_mps: ['cut-in speed', 'm/s'], initial_relative_distance_m: ['start offset ahead of ego', 'm']};
  const parts = parameters.map(item => { const [text, unit] = names[item.name] || [item.name, '']; return `${text} ${item.low}–${item.high} ${unit}`; });
  return `The optimizer chooses the cut-in car's ${parts.join(', ')} within these outer ranges. It couples starting position with speed when the scene allows an estimated merge window.`;
}
export function progressText(job) {
  const best = job.best_score_s === null ? 'no qualifying run yet' : `best score ${job.best_score_s.toFixed(2)} s`;
  return `Simulation ${job.completed} of ${job.total} · ${best} · ${job.in_level} in measured Ag ${job.requested_level} (collision-free) · ${job.collisions} collisions`;
}
export function levelSummary(job) {
  const order = ['1', '2', '3', '4', '5', 'none'];
  const parts = order.filter(key => job.levels?.[key]).map(key => `${key === 'none' ? 'unclassified' : `level ${key}`}: ${job.levels[key]}`);
  return parts.length ? parts.join(', ') : 'no simulations finished';
}
export function searchText(metrics) {
  const search = metrics?.search;
  if (!search) return '';
  const p = search.parameters;
  const scoring = Object.hasOwn(search, 'score_s')
    ? `${metrics.summary_version === 'web-ttc-lct-floors-v11' ? '' : 'legacy '}robustness ${quantity(search.score_s, 's')}`
    : `legacy matching loss ${search.matching_loss?.toFixed(3) ?? 'n/a'}`;
  return `Optimizer result ${search.rank} of ${search.kept} (target Ag ${search.requested_level}) · simulation ${search.attempt} of ${search.attempts} · ${scoring} · planned merge duration ${p.lane_change_duration_s.toFixed(2)} s · trigger gap ${p.target_gap_m.toFixed(1)} m · cut-in speed ${p.cutin_speed_mps.toFixed(1)} m/s · start offset ${p.cutin_offset_m.toFixed(1)} m`;
}
export function validateReplay(data) {
  // Takes the saved {record, metrics}; returns the internal replay {log, metrics, hz}.
  const {record, metrics} = data;
  const hz = record?.simulation?.physics_hz;
  if (!Number.isInteger(hz) || hz <= 0 || metrics?.physics_hz !== hz || !Array.isArray(record.frames)) throw Error('Invalid replay metadata');
  if (!Array.isArray(metrics.pairs) || metrics.termination_reason !== record.termination_reason) throw Error('Invalid recorded metrics');
  metrics.pairs.forEach(pair => {
    if (![pair.min_gap_m, pair.min_ttc_s].every(value => value === null || Number.isFinite(value))) throw Error('Invalid metric values');
  });
  const entries = record.frames.map((frame, index) => {
    if (frame?.tick !== index) throw Error('Invalid replay clock');
    const vehicles = ROLES.map(role => ({...frame[role], role: label(role)}));
    vehicles.forEach(v => {
      if (![v.x_m, v.y_m, v.heading_rad, v.speed_mps, v.length_m, v.width_m].every(Number.isFinite) || v.length_m <= 0 || v.width_m <= 0 || v.speed_mps < 0 || typeof v.collided !== 'boolean') throw Error('Invalid replay geometry');
    });
    return {snapshot: {tick: frame.tick, vehicles, phase: frame.cutin_phase}};
  });
  return {hz, metrics, log: {scenario: record.scenario, entries, termination_reason: record.termination_reason, record}};
}

async function start() {
  const $ = id => document.getElementById(id);
  const fields = [
    ['scenario.seed', 'Scenario seed', 0, null, 1],
    ['scenario.duration_s', 'Horizon (s)', 0.1, 60, 0.1],
    ['scenario.ego.x_m', 'Ego x (m)', 0, null, 'any'],
    ['scenario.ego.speed_mps', 'Ego speed (m/s)', 0, 40, 'any'],
    ['scenario.front.x_m', 'Front x (m)', 0, null, 'any'],
    ['scenario.front.speed_mps', 'Front speed (m/s)', 0, 40, 'any'],
    ['simulation.physics_hz', 'Physics Hz', 1, 120, 1],
    ['simulation.controller_hz', 'Controller Hz', 1, 120, 1],
    ['evaluation.gap_warning_m', 'Gap warning (m)', 0, null, 'any'],
    ['evaluation.ttc_warning_s', 'TTC warning (s)', 0, null, 'any'],
    ['search.top_k', 'Scenarios to keep', 1, 10, 1],
    ['search.max_attempts', 'Simulations (max)', 1, 300, 1],
    ['search.n_initial', 'Random starts', 1, 300, 1],
    ['search.optimizer_seed', 'Optimizer seed', 0, null, 1],
  ];
  const FORM_ROLES = ['ego', 'front'];  // The cut-in car is placed by the optimizer.
  const controls = new Map();
  let busy = false, optimizerMissing = false;
  let defaults, input, record = null, hz = 30, index = 0, playing = false, last = null, time = 0;
  const get = (object, path) => path.split('.').reduce((value, key) => value[key], object);
  function set(object, path, value) {
    const parts = path.split('.');
    const leaf = parts.pop();
    parts.reduce((target, key) => target[key], object)[leaf] = value;
  }
  async function request(url, options = {}) {
    const response = await fetch(url, options);
    const data = await response.json();
    if (!response.ok) throw Error(data.error || `HTTP ${response.status}`);
    return data;
  }
  function message(text) { $('status').textContent = text; }
  function feedback(text, kind) {
    $('run-feedback').textContent = text;
    $('run-feedback').className = `feedback ${kind}`;
    $('run-feedback').hidden = false;
  }
  function updatePositions() {
    if (!input) return [];
    const scenario = structuredClone(input.scenario);
    FORM_ROLES.forEach(role => {
      scenario[role].x_m = controls.get(`scenario.${role}.x_m`).number.valueAsNumber;
      controls.get(`scenario.${role}.x_m`).number.removeAttribute('aria-invalid');
    });
    const issues = initialPositionIssues(scenario, defaults.vehicle);
    $('position-error-list').replaceChildren();
    issues.forEach(issue => {
      const item = document.createElement('li'); item.textContent = issue.message; $('position-error-list').append(item);
      issue.paths.forEach(path => controls.get(path).number.setAttribute('aria-invalid', 'true'));
    });
    $('position-errors').hidden = !issues.length;
    $('run').disabled = busy || optimizerMissing || !!issues.length;
    return issues;
  }
  function preset() {
    input = structuredClone(defaults);
    input.scenario.seed = randomSeed();
    fields.forEach(([path]) => {
      controls.get(path).number.value = get(input, path);
      controls.get(path).sync();
    });
    setLevel(input.search.aggressiveness);
    updateOffsets();
    $('run-feedback').hidden = true;
    $('go-replay').hidden = true;
  }
  const getLevel = () => Number(document.querySelector('input[name=level]:checked')?.value);
  function setLevel(level) {
    const radio = document.querySelector(`input[name=level][value="${level}"]`);
    if (radio) radio.checked = true;
    $('level-hint').textContent = levelText(getLevel(), defaults.search.levels);
  }
  function buildLevels(levels) {
    $('level').replaceChildren(...levels.map(({level, ttc_lower_s}) => {
      const label = document.createElement('label'); label.className = 'level-option';
      const radio = document.createElement('input'); radio.type = 'radio'; radio.name = 'level'; radio.value = String(level);
      const number = document.createElement('strong'); number.textContent = level;
      const name = document.createElement('span'); name.textContent = level === 1 ? 'mildest' : level === levels.length ? 'most aggressive' : '\u00a0';
      const range = document.createElement('small'); range.textContent = `TTC above ${ttc_lower_s} s`;
      label.append(radio, number, name, range);
      return label;
    }));
  }
  // The scenario seed is fresh for every page load, reset and new input.
  function newSeed() {
    const seed = controls.get('scenario.seed');
    seed.number.value = randomSeed();
    seed.sync();
  }
  function pause() { playing = false; last = null; $('play').textContent = 'Play'; }
  function draw() {
    const canvas = $('road'), ctx = canvas.getContext('2d');
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    if (!record?.log.entries.length) {
      ctx.fillStyle = '#8b98a5'; ctx.font = '500 15px system-ui, sans-serif'; ctx.textAlign = 'center';
      ctx.fillText(record ? 'This run has no replay samples' : 'Run a scenario to see its replay here', canvas.width / 2, canvas.height / 2 + 5);
      ctx.textAlign = 'start';
      return;
    }
    const snapshot = record.log.entries[index].snapshot;
    const ego = snapshot.vehicles.find(v => v.role === 'ego');
    // Horizontal scale (px per metre) and camera origin depend on the chosen view.
    // Lanes keep a readable height (vscale) even when the view is zoomed far out.
    let scale = 6, originX = (ego?.x_m || 0) - canvas.width * 0.2 / scale;
    const view = $('view').value;
    if (view === 'wide') {
      scale = 3; originX = (ego?.x_m || 0) - canvas.width * 0.15 / scale;
    } else if (view === 'fit') {
      const left = Math.min(...snapshot.vehicles.map(v => v.x_m - v.length_m / 2));
      const right = Math.max(...snapshot.vehicles.map(v => v.x_m + v.length_m / 2));
      scale = Math.max(0.3, Math.min(8, canvas.width * 0.86 / Math.max(right - left, 1)));
      originX = left - canvas.width * 0.07 / scale;
    }
    const vscale = Math.max(scale, 6);
    const road = record.log.scenario.road;
    const laneWidth = road.lane_width_m;
    const x = world => (world - originX) * scale;
    const y = world => canvas.height / 2 + (world - laneWidth) * vscale;
    const startX = Math.max(0, Math.min(canvas.width, x(0)));
    const endX = Math.max(0, Math.min(canvas.width, x(road.length_m)));
    ctx.fillStyle = '#3b434b';
    ctx.fillRect(startX, y(-laneWidth / 2), endX - startX, laneWidth * LANE_COUNT * vscale);
    ctx.strokeStyle = '#edf0ef';
    ctx.lineDashOffset = laneDashOffset(originX, scale, startX);
    for (let lane = 0; lane <= LANE_COUNT; lane++) {
      ctx.setLineDash(lane === 0 || lane === LANE_COUNT ? [] : LANE_DASH);
      ctx.beginPath(); ctx.moveTo(startX, y((lane - 0.5) * laneWidth)); ctx.lineTo(endX, y((lane - 0.5) * laneWidth)); ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.lineDashOffset = 0;
    const colors = {ego: '#50b4ff', front: '#64dc82', cut_in: '#ff9632'};
    snapshot.vehicles.forEach(v => {
      // Draw in metres under a (possibly non-uniform) scale, with a minimum on-screen size.
      const length = Math.max(v.length_m, 12 / scale), width = Math.max(v.width_m, 6 / vscale);
      ctx.save(); ctx.translate(x(v.x_m), y(v.y_m)); ctx.scale(scale, vscale); ctx.rotate(v.heading_rad);
      ctx.fillStyle = v.collided ? '#ff5d68' : (colors[v.role] || '#eee');
      ctx.fillRect(-length / 2, -width / 2, length, width);
      ctx.lineWidth = 1 / Math.min(scale, vscale); ctx.strokeStyle = '#101923';
      ctx.strokeRect(-length / 2, -width / 2, length, width);
      ctx.restore();
    });
    ctx.fillStyle = '#fff'; ctx.font = '600 12px system-ui, sans-serif';
    snapshot.vehicles.forEach(v => ctx.fillText(v.role, x(v.x_m) - 16, y(v.y_m) - 16));
    $('seek').value = index;
    $('clock').textContent = `tick ${snapshot.tick} · ${(snapshot.tick / hz).toFixed(3)} s · cut-in ${snapshot.phase}`;
  }
  function show(data, id) {
    ({hz} = record = validateReplay(data)); index = 0; time = 0; pause();
    $('clock').textContent = 'No samples';
    $('seek').max = Math.max(0, record.log.entries.length - 1);
    $('seek').disabled = $('play').disabled = !record.log.entries.length;
    $('play').classList.toggle('replay-ready', !!record.log.entries.length);
    const m = record.metrics;
    const shown = figures(m);
    $('fig-ttc').textContent = shown.ttc.value; $('fig-ttc-note').textContent = shown.ttc.note;
    $('fig-lct-label').textContent = shown.lct.label; $('fig-lct').textContent = shown.lct.value; $('fig-lct-note').textContent = shown.lct.note;
    $('fig-score-label').textContent = shown.score.label; $('fig-score').textContent = shown.score.value; $('fig-score-note').textContent = shown.score.note;
    $('result-detail').textContent = detailText(m, record.log.termination_reason);
    message(`Loaded ${id}. ${record.log.entries.length ? 'Click Play to start recorded replay; no refresh needed.' : 'No replay samples; check termination and diagnostics.'} Complete does not mean safe.`);
    draw();
  }
  // The built-in "default" run is recomputed on load and kept only in memory;
  // saved runs live in the runs folder, one subfolder per name.
  let defaultRecord = null, defaultError = '', sessionRuns = [], nameEdited = false;
  const runUrl = id => `/api/runs/${encodeURIComponent(id)}`;
  // Next "Input N" counts only this page session's runs, so every session starts at Input 1.
  function nextInputName() {
    const used = sessionRuns.map(run => /^input (\d+)$/i.exec(run.base)).filter(Boolean).map(match => Number(match[1]));
    return `Input ${Math.max(0, ...used) + 1}`;
  }
  // The dropdown lists only this session's runs; the runs folder keeps every saved run.
  function refresh(selected = '') {
    const options = (defaultRecord ? [{id: 'default', name: 'default'}] : []).concat(sessionRuns);
    $('saved').replaceChildren(...options.map(run => {
      const option = document.createElement('option'); option.value = run.id; option.textContent = run.name; return option;
    }));
    if (selected) $('saved').value = selected;
    if (!nameEdited) $('run-name').value = nextInputName();
  }
  $('run-name').addEventListener('input', () => { nameEdited = true; });
  async function loadById(id) { show(id === 'default' ? defaultRecord : await request(runUrl(id)), id); }
  const POST = {'Content-Type': 'application/json', 'X-Cutin-Request': '1'};
  let jobId = null;
  const wait = ms => new Promise(resolve => setTimeout(resolve, ms));
  function showProgress(job) {
    $('progress-box').hidden = false;
    $('progress').max = Math.max(1, job.total);
    $('progress').value = job.completed;
    $('progress-text').textContent = progressText(job);
  }
  // The page only polls; the server runs every simulation in a background job.
  async function follow(id) {
    for (;;) {
      const job = await request(`/api/optimize/${id}`);
      showProgress(job);
      if (job.state !== 'running') return job;
      await wait(500);
    }
  }
  $('cancel').onclick = async () => {
    if (!jobId) return;
    $('cancel').disabled = true;
    try { await request(`/api/optimize/${jobId}/cancel`, {method: 'POST', headers: POST, body: '{}'}); }
    catch (error) { feedback(`Cancel failed: ${error.message}`, 'error'); }
  };
  function searchPayload() {
    const {aggressiveness, top_k, max_attempts, n_initial, optimizer_seed} = input.search;
    return {aggressiveness, top_k, max_attempts, n_initial, optimizer_seed};
  }
  $('scenario-form').addEventListener('submit', async event => {
    event.preventDefault();
    const name = $('run-name').value.trim().replace(/\s+/g, ' ') || nextInputName();
    if (name.toLowerCase() === 'default' || sessionRuns.some(run => run.base.toLowerCase() === name.toLowerCase())) { feedback(`The name "${name}" is already used in this session. Pick another name.`, 'error'); return; }
    if (busy || updatePositions().length) return;
    busy = true; $('run').disabled = true; $('run').textContent = 'Optimizing…';
    $('go-replay').hidden = true; $('cancel').disabled = false;
    feedback('Optimizing… the replay above updates when the search finishes.', '');
    pause(); message('Searching for scenarios…');
    try {
      fields.forEach(([path]) => set(input, path, Number(document.querySelector(`[data-path="${path}"]`).value)));
      input.search.aggressiveness = getLevel();
      const body = {scenario: input.scenario, simulation: input.simulation, evaluation: input.evaluation, search: searchPayload(), name};
      jobId = (await request('/api/optimize', {method: 'POST', headers: POST, body: JSON.stringify(body)})).id;
      const job = await follow(jobId);
      if (job.state === 'cancelled') { feedback(`Cancelled after ${job.completed} simulations. Nothing was saved.`, ''); message('Search cancelled.'); return; }
      if (job.state === 'error') throw Error(job.error);
      const where = `${job.completed} simulations · ${levelSummary(job)} · ${job.collisions} collisions`;
      if (!job.results.length) {
        feedback(`No collision-free scenario qualified for Ag ${job.requested_level} (${where}). Try more simulations, another level, or different ego and front positions.`, 'error');
        message(`No collision-free matching scenario for Ag ${job.requested_level}.`);
        return;
      }
      const loaded = [];
      for (const result of job.results) loaded.push([result, await request(runUrl(result.id))]);
      loaded.forEach(([result]) => sessionRuns.push({id: result.id, name: `${name} · result ${result.rank}`, base: name}));
      nameEdited = false;
      refresh(job.results[0].id);
      show(loaded[0][1], job.results[0].id);
      feedback(`Kept ${job.results.length} of ${job.top_k} requested scenarios in measured Ag ${job.requested_level} (${where}). ${job.note ? `${job.note} ` : ''}Result 1 is loaded in the replay above${job.results.length > 1 ? '; the others are in its dropdown' : ''}. All kept results are in the runs folder.`, 'success');
      $('go-replay').hidden = false;
    } catch (error) { feedback(`Optimization failed: ${error.message}`, 'error'); message(error.message); }
    finally { newSeed(); jobId = null; busy = false; $('progress-box').hidden = true; $('run').textContent = 'Optimize and save'; updatePositions(); }
  });
  $('go-replay').onclick = () => {
    document.querySelector('.replay-panel').scrollIntoView({behavior: 'smooth', block: 'start'});
    $('play').focus({preventScroll: true});
  };
  $('reset').onclick = () => preset();
  $('level').addEventListener('change', () => setLevel(getLevel()));
  $('refresh').onclick = () => refresh($('saved').value);
  $('load').onclick = async () => {
    try { const id = $('saved').value; if (id) await loadById(id); }
    catch (error) { message(error.message); }
  };
  // Picking a run in the list loads it; the button stays for keyboard and repeat loads.
  $('saved').addEventListener('change', () => $('load').click());
  $('play').onclick = () => { if (playing) pause(); else { if (index === record.log.entries.length - 1) {index = 0; time = 0;} playing = true; last = null; $('play').textContent = 'Pause'; } };
  $('view').addEventListener('change', draw);
  $('seek').oninput = () => { pause(); index = Number($('seek').value); time = index / hz; draw(); };
  function animate(now) {
    if (playing && record) {
      if (last !== null) time += (now - last) / 1000 * Number($('speed').value);
      last = now; index = frameIndex(time, hz, record.log.entries.length); draw();
      if (index === record.log.entries.length - 1) pause();
    }
    requestAnimationFrame(animate);
  }
  requestAnimationFrame(animate);
  function updateOffsets() {
    const delta = controls.get('scenario.front.x_m').number.valueAsNumber - controls.get('scenario.ego.x_m').number.valueAsNumber;
    const text = Number.isFinite(delta) ? `${delta >= 0 ? '+' : ''}${delta.toFixed(2)} m` : 'n/a';
    $('offsets').textContent = `Initial center offset · front − ego: ${text}`;
    updatePositions();
  }
  fields.forEach(([path, text, min, max, step], index) => {
    const field = document.createElement('div'); field.className = 'field';
    const label = document.createElement('label'); label.textContent = text; label.htmlFor = `parameter-${index}`;
    const number = document.createElement('input'); number.type = 'number'; number.id = label.htmlFor;
    number.required = true; number.step = step; number.dataset.path = path;
    if (min !== null) number.min = min;
    if (max !== null) number.max = max;
    field.append(label, number);
    let group, quick;
    if (FORM_ROLES.includes(path.split('.')[1])) {
      const role = path.split('.')[1];
      group = `${role}-fields`;
    } else if (path.startsWith('search.')) {
      group = path === 'search.top_k' ? 'search-fields' : 'budget-fields';
      if (path === 'search.top_k') quick = [1, 10, 1];
    } else if (path.startsWith('simulation.')) group = 'numerical-fields';
    else if (path.startsWith('evaluation.')) { group = 'evaluation-fields'; quick = [0, 10, 0.1]; }
    else { group = 'experiment-fields'; if (path.endsWith('duration_s')) quick = [0.1, 60, 0.1]; }
    let sync = () => {};
    if (quick) {
      const [low, high, increment] = quick;
      const slider = document.createElement('input'); slider.type = 'range';
      slider.min = low; slider.max = high; slider.step = increment;
      slider.dataset.sliderPath = path; slider.setAttribute('aria-label', `${text} slider`);
      const hint = document.createElement('small'); hint.className = 'precision-hint'; hint.hidden = true;
      sync = () => {
        const value = number.valueAsNumber;
        if (Number.isFinite(value)) slider.value = value;
        hint.textContent = sliderHint(value, Number(slider.value), low, high, increment);
        hint.hidden = !hint.textContent;
      };
      slider.addEventListener('input', () => { number.value = slider.value; sync(); updateOffsets(); });
      field.append(slider, hint);
    }
    number.addEventListener('input', () => { sync(); updateOffsets(); });
    controls.set(path, {number, sync});
    $(group).append(field);
  });
  draw();
  try { defaults = await request('/api/defaults');
    buildLevels(defaults.search.levels);
    $('search-ranges').textContent = rangesText(defaults.search.parameters);
    preset();
    if (!defaults.search.available) {
      optimizerMissing = true; $('run').disabled = true;
      feedback('The optimizer needs scikit-learn and SciPy. Run "uv sync --extra bo", then restart "cutin web".', 'error');
    }
    // The built-in default is computed for display only; ?autorun=0 skips it (used by the smoke script).
    if (new URLSearchParams(location.search).get('autorun') !== '0') {
      try { defaultRecord = await request('/api/runs', {method: 'POST', headers: {'Content-Type': 'application/json', 'X-Cutin-Request': '1'}, body: JSON.stringify({scenario: input.scenario, simulation: input.simulation, evaluation: input.evaluation, save: false})}); }
      catch (error) { defaultError = error.message; }
    }
    refresh();
    if (defaultRecord) { $('saved').value = 'default'; show(defaultRecord, 'default'); }
    else message(defaultError ? `Default run failed: ${defaultError}. Restart "cutin web" so the server matches this page.` : 'Ready. Choose a level and click Optimize and save.');
  }
  catch (error) { message(error.message); $('run').disabled = true; }
}

if (typeof document !== 'undefined') start();
