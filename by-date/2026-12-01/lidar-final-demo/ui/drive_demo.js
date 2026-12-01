const byId = id => document.getElementById(id);
const finite = Number.isFinite;
const text = (id, value) => { byId(id).textContent = value; };
const fixed = (value, digits = 1) => finite(value) ? value.toFixed(digits) : '—';
const kmh = value => finite(value) ? value * 3.6 : null;
const colors = {point: '#69e1d2', path: '#75aaff', warning: '#ffbd7a', risk: '#ff8b99', muted: '#a4b8c8'};
const params = new URLSearchParams(location.search);
const replay = params.get('run');
let last, latest, run, samples = [], pinned = false, snowBefore = params.get('view') === 'before';
let filterPending, filterError = '';

function surface(id) {
  const canvas = byId(id);
  const w = canvas.clientWidth, h = canvas.clientHeight, ratio = Math.min(devicePixelRatio || 1, 2);
  const width = Math.round(w * ratio), height = Math.round(h * ratio);
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  const c = canvas.getContext('2d');
  c.setTransform(ratio, 0, 0, ratio, 0, 0);
  c.fillStyle = '#0b131e';
  c.fillRect(0, 0, w, h);
  c.font = '11px system-ui';
  return {c, w, h};
}

function path(c, points, color, width = 1, dash = []) {
  if (points.length < 2) return;
  c.beginPath();
  points.forEach(([x, y], i) => i ? c.lineTo(x, y) : c.moveTo(x, y));
  c.setLineDash(dash);
  c.strokeStyle = color;
  c.lineWidth = width;
  c.stroke();
  c.setLineDash([]);
}

function worldBounds(data) {
  const full = data.metadata?.overview_routes?.flat() || [];
  if (data.metadata?.scenario?.bounds) return data.metadata.scenario.bounds;
  const route = full.length ? full : data.route || [];
  if (!route.length) return [-15, 15, -20, 20];
  return [Math.min(...route.map(p => p[0])) - 12, Math.max(...route.map(p => p[0])) + 12,
          Math.min(...route.map(p => p[1])) - 8, Math.max(...route.map(p => p[1])) + 8];
}

function drawMap(data) {
  const {c, w, h} = surface('map');
  const [x0, x1, y0, y1] = worldBounds(data);
  const scale = Math.min((w - 30) / (x1 - x0), (h - 26) / (y1 - y0));
  const pin = ([x, y]) => [w / 2 + (x - (x0 + x1) / 2) * scale, h / 2 + (y - (y0 + y1) / 2) * scale];
  for (let x = Math.ceil(x0 / 5) * 5; x <= x1; x += 5)
    path(c, [pin([x, y0]), pin([x, y1])], '#1d2c3a');
  for (let y = Math.ceil(y0 / 5) * 5; y <= y1; y += 5)
    path(c, [pin([x0, y]), pin([x1, y])], '#1d2c3a');
  c.fillStyle = colors.muted;
  c.fillText('↑ 북', 12, 19);
  path(c, [[12, h - 16], [12 + 5 * scale, h - 16]], colors.muted, 2);
  c.fillText('5 m', 18 + 5 * scale, h - 12);
  const ego = data.ego;
  if (!finite(ego?.x) || !finite(ego?.y)) return;

  const decision = data.decision || {};
  const at = pin([ego.x, ego.y]);
  for (const [x, y, state] of decision.probes || []) {
    const dest = pin([x, y]);
    const color = state === 'blocked' ? colors.warning : state === 'clear' ? colors.point : '#587084';
    path(c, [at, dest], color, 1, [4, 4]);
    c.fillStyle = color;
    c.fillRect(dest[0] - 3, dest[1] - 3, 6, 6);
  }
  c.save();
  const corner = pin([x0, y0]);
  c.beginPath();
  c.rect(corner[0], corner[1], (x1 - x0) * scale, (y1 - y0) * scale);
  c.clip();
  path(c, (data.route || []).map(pin), colors.path, 2.8);
  for (const [x, y, z] of data.points || []) {
    const [px, py] = pin([x, y]);
    c.fillStyle = z > 1.2 ? '#88f0de' : '#4a99a2';
    c.fillRect(px, py, 1.8, 1.8);
  }
  if (snowBefore) {
    c.fillStyle = '#ff9b4c';
    for (const point of data.evaluation?.snow_preview?.points || []) {
      const [x, y] = pin(point);
      c.fillRect(x - 1, y - 1, 2.4, 2.4);
    }
  }
  const ids = new Set(decision.ids || []);
  for (const track of data.tracks || []) {
    const focused = ids.has(track.id);
    const snowMode = data.metadata?.scenario?.snow_mode;
    const boxes = track.display_boxes;
    if (!focused && (track.hits || 0) < (snowMode ? 3 : 2)) continue;
    if (!boxes && !focused && snowMode && ((!data.metadata?.scenario?.snow_point_support && snowMode !== 'hybrid') ||
        !track.observed || Math.max(track.hi[0] - track.lo[0], track.hi[1] - track.lo[1]) > 5 ||
        track.hi[2] - track.lo[2] < .18)) continue;
    const color = focused ? colors.risk : '#60949a';
    const width = focused ? 2.1 : .75;
    let labelAt;
    if (boxes) {
      for (const box of boxes) {
        const [x, y] = box.center;
        const yaw = box.yaw * Math.PI / 180;
        const cosine = Math.cos(yaw), sine = Math.sin(yaw);
        const u = Math.max(2 / scale, box.extent[0]), v = Math.max(2 / scale, box.extent[1]);
        const corners = [[-u, -v], [u, -v], [u, v], [-u, v]]
          .map(([dx, dy]) => pin([x + dx * cosine - dy * sine, y + dx * sine + dy * cosine]));
        path(c, [...corners, corners[0]], color, width);
        labelAt ??= [Math.min(...corners.map(p => p[0])), Math.min(...corners.map(p => p[1]))];
      }
    } else {
      const [x, y] = pin(track.lo);
      const [xx, yy] = pin(track.hi);
      c.strokeStyle = color;
      c.lineWidth = width;
      c.strokeRect(x, y, Math.max(4, xx - x), Math.max(4, yy - y));
      labelAt = [x, y];
    }
    if (focused && labelAt) {
      c.fillStyle = color;
      c.fillText('#' + track.id, Math.min(w - 33, labelAt[0]), Math.max(11, labelAt[1] - 5));
    }
  }
  c.restore();
  c.save();
  c.translate(...at);
  c.rotate(ego.yaw * Math.PI / 180);
  c.fillStyle = '#e6f2ff';
  c.beginPath();
  c.moveTo(9, 0);
  c.lineTo(-6, 5);
  c.lineTo(-3, 0);
  c.lineTo(-6, -5);
  c.closePath();
  c.fill();
  c.restore();
}

function markers(data) {
  const evaluation = data.evaluation || {};
  const scenario = data.metadata?.scenario;
  if (scenario?.manual_crosswalk) {
    return [['보행자 관련 제동', evaluation.walker_brake_s], ['횡단 완료', evaluation.first_crosswalk_completed_s],
            ['오토바이 출발', evaluation.motorcycle_launch_s], ['오토바이 관련 제동', evaluation.motorcycle_brake_s]];
  }
  if (scenario?.snow_mode && scenario.demo === 'walker') {
    return [['보행 시작 입력', evaluation.first_input_s], ['보행자 관련 제동', evaluation.walker_brake_s],
            [scenario.walker_section === 'west' ? '밴 뒤 복귀' : '횡단 완료', evaluation.walker_clear_s],
            ['재출발', evaluation.walker_resume_s]];
  }
  if (scenario?.snow_mode && !finite(evaluation.motorcycle_launch_s)) {
    const snow = evaluation.snow || {};
    return [['보행자 관측', snow.crossing_observed_s], ['보행자 관련 제동', snow.crossing_risk_during_brake_s],
            ['보행자 횡단 완료', evaluation.first_crosswalk_completed_s], ['횡단 후 출발', snow.resumed_after_crosswalk_s]];
  }
  const episode = data.timeline?.at(-1) || {};
  if (data.metadata?.scenario?.enter_overtake) {
    return [['Enter 입력', evaluation.enter_s], ['실제 출발', evaluation.motorcycle_launch_s],
            ['출발 후 관측', evaluation.motorcycle_observed_after_enter_s], ['오토바이 관련 제동', evaluation.motorcycle_brake_s]];
  }
  if (['traffic', 'truck'].includes(data.metadata?.scenario?.demo)) {
    return [['제동', episode.brake_at], ['정지', episode.stopped_at],
            ['경로 확인', episode.clear_at], ['재출발', episode.resumed_at]];
  }
  return data.metadata?.scenario?.demo === 'motorcycle'
    ? [['감속 결정', evaluation.first_precaution_s], ['제동 10% 초과', evaluation.first_brake_s],
       ['첫 반사점', evaluation.first_return_s], ['정지', episode.stopped_at]]
    : [['보행 시작 입력', evaluation.first_input_s], ['제동', episode.brake_at], ['정지', episode.stopped_at], ['재출발', episode.resumed_at]];
}

function drawChart(data) {
  const {c, w, h} = surface('history');
  const end = Math.max(5, data.sim_s || 0), start = Math.max(0, end - 24);
  const subset = samples.filter(s => s.sim_s >= start && s.sim_s <= data.sim_s);
  const peak = Math.ceil(Math.max(10, ...subset.flatMap(s => [kmh(s.ego.speed_m_s) || 0, kmh(s.ego.target_speed_m_s) || 0])) / 5) * 5;
  const left = 35, right = w - 41, top = 15, bottom = h - 22;
  const x = value => left + (value - start) / (end - start) * (right - left);
  const y = frac => bottom - frac * (bottom - top);
  c.fillStyle = colors.muted;
  for (const frac of [0, .5, 1]) {
    path(c, [[left,y(frac)], [right,y(frac)]], '#253747');
    c.fillText(String(peak * frac), 5, y(frac) + 4);
    c.fillText(Math.round(frac * 100) + '%', right + 5, y(frac) + 4);
  }
  for (const [, t] of markers(data)) {
    if (finite(t) && t >= start && t <= end) path(c, [[x(t), top], [x(t), bottom]], '#73899b', 1, [3, 4]);
  }
  c.fillText(fixed(start, 0) + ' s', left, h - 6);
  c.fillText(fixed(end, 0) + ' s', right - 23, h - 6);
  path(c, subset.filter(s => finite(s.ego.speed_m_s)).map(s => [x(s.sim_s), y(kmh(s.ego.speed_m_s) / peak)]), colors.point, 2.2);
  path(c, subset.filter(s => finite(s.ego.target_speed_m_s)).map(s => [x(s.sim_s), y(kmh(s.ego.target_speed_m_s) / peak)]), colors.path, 1.6, [4, 3]);
  path(c, subset.filter(s => finite(s.ego.brake)).map(s => [x(s.sim_s), y(s.ego.brake)]), colors.warning, 1.8);
}

const plainReasons = new Map([
  ['관측 후보와 자기 경로의 미래 점유 겹침', '물체가 주행 경로와 겹칠 것으로 보여 정지'],
  ['관측된 경로 점유 해소', '주행 경로에서 위험이 보이지 않음'],
  ['이전 위험 후보가 LiDAR 관측에서 사라짐 · 통과 공간 관측 대기', '물체가 시야에서 사라져, 지나갈 길을 다시 확인 중'],
  ['이전 위험 후보가 화면에서 사라짐 · 통과 공간 관측 대기', '물체가 시야에서 사라져, 지나갈 길을 다시 확인 중'],
  ['경로 해소 확인 중', '지나갈 길이 비었는지 확인 중'],
  ['라이다 갱신 지연으로 진행 보류', '새 LiDAR 값이 늦어 잠시 대기'],
  ['북쪽 접근로 가림 · 교차 구간 전 감속', '북쪽 시야가 가려져 좌회전 전에 감속'],
  ['회전 위험 관측 없음', '좌회전 경로에서 위험을 발견하지 못함'],
  ['좌회전 교차 구간 진입 전 후방 접근 후보 관측 대기', '뒤에서 오는 물체를 확인하며 대기'],
  ['위험 해소(빠져나감 확인) · 회전 속도 복귀', '물체가 지나가 좌회전 속도로 복귀'],
  ['시간 제한 · 좌회전 미완료', '제한 시간 안에 좌회전하지 못함'],
  ['최소 간격 기준 중단', '시험 중단 · 간격 기준보다 가까워짐'],
  ['주행 완료 · 평가 기준 미통과', '주행은 끝났지만 시험 기준 미달'],
  ['주행 완료 · 정차 차량 대조에서 제동', '보행자가 없는 시험에서도 제동'],
]);

function readableReason(value) {
  if (plainReasons.has(value)) return plainReasons.get(value);
  if (value.startsWith('급정거:')) return '위험 물체가 가까워 급제동';
  if (value.startsWith('예정 경로가 다른 관측 후보')) return '예정 경로와 겹치는 물체가 있어 정지';
  if (value.startsWith('뒤 같은 차로 후보')) return '뒤에서 같은 차로로 접근 중 · 주행 유지';
  if (value.startsWith('왼쪽 뒤 후보와 겹침 예상')) return value.endsWith('정지')
    ? '왼쪽 뒤에서 오는 물체 때문에 진입 전 정지' : '왼쪽 뒤에서 오는 물체와 간격을 두려고 감속';
  if (value.startsWith('뒤·옆 후보와 간격이 남는 속도')) return '뒤·옆 물체와 간격을 두려고 감속';
  if (value.startsWith('옆 후보가 이미 가까움')) return '옆 물체가 가까워 정지';
  return value;
}

function render(data) {
  if (run !== data.run_id && !replay) {
    samples = [];
    filterPending = null;
    filterError = '';
  }
  run = data.run_id;
  last = data;
  const ego = data.ego || {}, evaluation = data.evaluation || {};
  if (!replay && finite(data.sim_s) && samples.at(-1)?.frame !== data.frame && data.ego) {
    samples.push({frame: data.frame, sim_s: data.sim_s, ego});
    if (samples.length > 400) samples.shift();
  }
  const scenario = data.metadata?.scenario;
  const snow = evaluation.snow;
  const filterMode = snow?.mode || scenario?.snow_mode;
  const command = evaluation.motorcycle_command_kmh;
  const label = scenario?.title || '시연 준비 중';
  const details = [];
  if (evaluation.demo_step) details.push(evaluation.demo_step);
  if (scenario?.demo === 'motorcycle') {
    if (scenario.algorithm === 'reactive') details.push('기존 방식');
    if (scenario.algorithm === 'occlusion') details.push('가려진 곳을 고려해 감속');
    if (command > 0) details.push('설정 ' + command + ' km/h');
  }
  if (filterMode) {
    details.push('합성 눈 ' + fixed(scenario.snow_fraction * 100, 0) + '%');
    details.push(filterMode === 'hybrid' ? '눈 필터 켬' : '눈 필터 끔');
  }
  text('scenario', [label, ...details].join(' · '));
  const preview = evaluation.snow_preview;
  const filtered = filterMode === 'hybrid';
  const liveSwitch = !replay && scenario?.snow_switch && data.mode === 'live' && !data.finished;
  const stale = finite(data.wall_epoch_s) && Date.now() / 1000 - data.wall_epoch_s > 2;
  if (filterPending && (data.finished || (filterPending.id && snow?.filter_request_id === filterPending.id))) {
    filterPending = null;
    snowBefore = false;
  }
  if (filterPending && Date.now() > filterPending.deadline) {
    filterPending = null;
    filterError = '아직 적용을 확인하지 못했어요. 실시간 연결을 확인해 주세요.';
  }
  byId('snow-compare').hidden = !preview;
  byId('snow-switch').disabled = !liveSwitch || pinned || stale || Boolean(filterPending);
  text('snow-switch', filterPending ? '필터 적용 중…' :
    liveSwitch ? (filtered ? '눈 필터 끄기' : '눈 필터 켜기') : '눈 필터 켜기/끄기');
  text('snow-switch-hint', replay ? '저장된 기록이에요. 눈 시연을 시작하면 조작할 수 있어요.' :
    pinned ? '실시간 보기를 누르면 현재 주행으로 돌아가요.' :
    !liveSwitch ? '눈 시연 주행 중에 조작할 수 있어요.' :
    stale ? 'CARLA에서 새 관측을 기다리는 중이에요.' : filtered ? '현재 필터 켬' : '현재 필터 끔');
  text('snow-error', filterError);
  byId('snow-error').hidden = !filterError;
  byId('snow-before').hidden = !filtered || !preview;
  byId('snow-after').hidden = !filtered || !preview;
  byId('snow-pin').hidden = Boolean(replay) || !preview;
  byId('snow-before').setAttribute('aria-pressed', String(snowBefore));
  byId('snow-after').setAttribute('aria-pressed', String(!snowBefore));
  byId('snow-pin').setAttribute('aria-pressed', String(pinned));
  text('snow-pin', pinned ? '실시간 보기' : '화면 고정');
  byId('removed-legend').hidden = !preview || !filtered || !snowBefore;
  text('point-legend', preview && filtered ? '필터를 통과한 점' : 'LiDAR가 잡은 점');
  if (preview) {
    text('snow-packet', '입력 ' + (preview.retained + preview.removed).toLocaleString() + '점 · 제거 ' +
         preview.removed.toLocaleString() + '점 · 통과 ' + preview.retained.toLocaleString() + '점');
  } else {
    text('snow-packet', '');
  }
  text('connection', pinned ? '화면 고정됨' : replay ? '저장 기록' : data.finished ? '시험 종료' : data.mode === 'waiting' ? '준비' : stale ? '새 값 대기' : '● 실시간');
  text('clock', fixed(data.sim_s, 2) + ' s');
  text('speed', fixed(kmh(ego.speed_m_s)));
  text('target', fixed(kmh(ego.target_speed_m_s)));
  text('brake', fixed(finite(ego.brake) ? ego.brake * 100 : null, 0));
  const reason = (data.finished ? data.phase : data.reason || data.phase) || '시험 시작을 기다리는 중';
  text('reason', readableReason(reason));
  const probes = data.decision?.probes || [];
  byId('probe-legend').hidden = !probes.length;
  text('evidence', snow?.snow_points ? '합성 눈 ' + snow.snow_points + '점 · 제거 ' + snow.removed_snow_points + '점 누적' : probes.length ? '북쪽 ' + probes.length + '곳 중 ' + probes.filter(p => p[2] === 'blocked').length + '곳 가려짐' :
    finite(data.focus?.center_distance_m) ? '물체 #' + data.focus.id + ' 중심까지 ' + fixed(data.focus.center_distance_m, 1) + ' m' : '');
  const motorcycleGap = scenario?.enter_overtake;
  text('gap-label', motorcycleGap ? '출발 후 오토바이와 최소 간격' : '시험 기록 · 가장 가까웠던 간격');
  const targetGap = evaluation.motorcycle_target_gap_m;
  byId('gap-target').hidden = !motorcycleGap || !finite(targetGap);
  text('gap-target', finite(targetGap) ? '목표 옆 간격 ' + fixed(targetGap, 2) + ' m' : '');
  const gap = motorcycleGap ? evaluation.motorcycle_min_gap_after_enter_m : evaluation.min_body_gap_m;
  const threshold = evaluation.gap_threshold_m;
  text('gap', finite(gap) ? fixed(gap, 2) + ' m' : '—');
  const failed = finite(gap) && finite(threshold) && gap < threshold;
  byId('gap').dataset.failed = String(failed);
  text('outcome', failed ? '기준 미달 · ' + fixed(threshold, 2) + ' m' :
    data.finished && evaluation.response_verified === false ? '보행자 때문에 제동했는지 확인 못함' :
    finite(threshold) ? '간격 기준 ' + fixed(threshold, 2) + ' m' : '');
  byId('moments').replaceChildren(...markers(data).map(([label, t]) => {
    const item = document.createElement('div'), name = document.createElement('small'), value = document.createElement('b');
    name.textContent = label;
    value.textContent = finite(t) ? fixed(t, 2) + ' s' : '—';
    item.append(name, value);
    return item;
  }));
  drawMap(data);
  drawChart(data);
}

async function live() {
  try {
    const response = await fetch('/api/telemetry', {cache: 'no-store'});
    if (!response.ok) throw new Error();
    latest = await response.json();
    if (pinned && latest.run_id !== run && latest.mode === 'live' && !latest.finished) pinned = false;
    if (!pinned) render(latest);
  } catch {
    if (!pinned) text('connection', '연결 끊김');
  }
  setTimeout(live, 200);
}

async function archive() {
  try {
    const query = '?run=' + encodeURIComponent(replay);
    const [response, finalResponse] = await Promise.all([fetch('/api/replay' + query), fetch('/api/history' + query)]);
    if (!response.ok) throw new Error();
    const rows = await response.json();
    if (!rows.length) throw new Error();
    if (finalResponse.ok) {
      const result = await finalResponse.json();
      if (result.latest?.finished) rows.push(result.latest);
    }
    const slider = byId('archive');
    samples = rows.filter(row => row.ego && finite(row.sim_s));
    slider.max = rows.length - 1;
    const requested = params.get('at');
    const target = requested === null ? NaN : Number(requested);
    let index = rows.length - 1;
    if (finite(target)) {
      const distance = row => finite(row.sim_s) ? Math.abs(row.sim_s - target) : Infinity;
      for (let i = 0; i < rows.length; i++) {
        if (distance(rows[i]) < distance(rows[index])) index = i;
      }
    }
    slider.value = index;
    slider.hidden = false;
    slider.addEventListener('input', () => render(rows[Number(slider.value)]));
    render(rows[index]);
  } catch {
    text('connection', '기록을 열 수 없음');
  }
}

byId('snow-switch').addEventListener('click', async () => {
  if (!last || pinned || replay || filterPending || last.finished) return;
  const pending = {id: null, deadline: Date.now() + 4500};
  const runId = last.run_id;
  const enabled = last.evaluation?.snow?.mode !== 'hybrid';
  filterPending = pending;
  filterError = '';
  render(last);
  try {
    const response = await fetch('/api/snow-filter', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({run_id: runId, enabled}),
    });
    const value = await response.json();
    if (!response.ok) throw new Error(value.error || '필터 요청이 실패했어요.');
    pending.id = value.request_id;
  } catch (error) {
    if (filterPending === pending) {
      filterPending = null;
      filterError = error.message || '필터 요청이 실패했어요.';
    }
  }
  if (last && last.run_id === runId) render(last);
});
byId('snow-before').addEventListener('click', () => { snowBefore = true; if (last) render(last); });
byId('snow-after').addEventListener('click', () => { snowBefore = false; if (last) render(last); });
byId('snow-pin').addEventListener('click', () => {
  pinned = !pinned;
  if (last) render(pinned ? last : latest || last);
});
window.addEventListener('resize', () => { if (last) render(last); });
render({mode: 'waiting'});
if (replay) archive(); else live();
