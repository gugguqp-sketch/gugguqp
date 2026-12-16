const byId = id => document.getElementById(id);
const finite = Number.isFinite;
const text = (id, value) => { byId(id).textContent = value; };
const fixed = (value, digits = 1) => finite(value) ? value.toFixed(digits) : '—';
const kmh = value => finite(value) ? value * 3.6 : null;
const colors = {point: '#69e1d2', path: '#75aaff', warning: '#ffbd7a', risk: '#ff8b99', muted: '#a4b8c8'};
const params = new URLSearchParams(location.search);
const replay = params.get('run');
const embeddedReplay = Boolean(replay) && params.get('embed') === '1' && window.parent !== window;
if (embeddedReplay) document.documentElement.classList.add('embedded');
let last, latest, run, samples = [], pinned = false, snowBefore = params.get('view') === 'before';
let showLanes = params.get('lanes') !== 'off', showHeat = params.get('heat') !== 'off', showTruth = params.get('truth') === 'on';
// 도색 차선 시연에서는 흐름 차선(보조) 층을 기본으로 숨겨 화면을 단순하게 한다.
let showFlow = params.get('flow') === 'on';
const flowVisible = data => showLanes && (!data.paint || showFlow);

// 흐름 차선 색: CARLA 좌표에서 0°=동, 90°=남, 180°=서, 270°=북.
const laneColors = {0: '#b79bff', 90: '#ffbd7a', 180: '#9be37f', 270: '#69e1d2'};
const compass = {0: '동', 90: '남', 180: '서', 270: '북'};
const quadrant = deg => ((Math.round(deg / 90) % 4) + 4) % 4 * 90;
const directionColor = deg => finite(deg) ? laneColors[quadrant(deg)] : '#8aa4bd';
const withAlpha = (hex, a) => hex + Math.round(Math.max(0, Math.min(1, a)) * 255).toString(16).padStart(2, '0');

function band(c, a, b, half, fill, stroke, dash = []) {
  const dx = b[0] - a[0], dy = b[1] - a[1], length = Math.hypot(dx, dy) || 1;
  const nx = -dy / length * half, ny = dx / length * half;
  c.beginPath();
  c.moveTo(a[0] + nx, a[1] + ny);
  c.lineTo(b[0] + nx, b[1] + ny);
  c.lineTo(b[0] - nx, b[1] - ny);
  c.lineTo(a[0] - nx, a[1] - ny);
  c.closePath();
  if (fill) { c.fillStyle = fill; c.fill(); }
  if (stroke) { c.setLineDash(dash); c.strokeStyle = stroke; c.lineWidth = 1; c.stroke(); c.setLineDash([]); }
}

function chevrons(c, a, b, deg, color, scale) {
  const length = Math.hypot(b[0] - a[0], b[1] - a[1]), spacing = Math.max(36, 7 * scale);
  const ux = Math.cos(deg * Math.PI / 180), uy = Math.sin(deg * Math.PI / 180), size = Math.max(4, .55 * scale);
  c.strokeStyle = color;
  c.lineWidth = 1.6;
  for (let t = spacing / 2; t < length; t += spacing) {
    const x = a[0] + (b[0] - a[0]) * t / length, y = a[1] + (b[1] - a[1]) * t / length;
    c.beginPath();
    c.moveTo(x - ux * size - uy * size * .8, y - uy * size + ux * size * .8);
    c.lineTo(x, y);
    c.lineTo(x - ux * size + uy * size * .8, y - uy * size - ux * size * .8);
    c.stroke();
  }
}

function tag(c, [x, y], label, color) {
  c.font = '10px system-ui';
  const width = c.measureText(label).width + 8;
  c.fillStyle = '#0b131ee0';
  c.fillRect(x - width / 2, y - 8, width, 15);
  c.fillStyle = color;
  c.textAlign = 'center';
  c.fillText(label, x, y + 3);
  c.textAlign = 'left';
}

function drawLanes(c, pin, scale, data) {
  const lanes = data.lanes;
  if (!lanes || !flowVisible(data)) return;
  if (showHeat) {
    const size = (lanes.heat_cell_m || 1) * scale;
    for (const [x, y, w, deg] of lanes.heat || []) {
      const [px, py] = pin([x, y]);
      c.fillStyle = withAlpha(directionColor(deg), Math.min(.6, .14 + .15 * w));
      c.fillRect(px - size / 2, py - size / 2, size, size);
    }
  }
  if (showTruth) {
    for (const [a, b] of data.metadata?.lane_truth?.lanes || []) path(c, [pin(a), pin(b)], '#cfd8e3aa', 1, [1, 3]);
    for (const [a, b] of data.metadata?.lane_truth?.centers || []) path(c, [pin(a), pin(b)], '#cfd8e3', 1.2);
  }
  for (const corners of lanes.junctions || []) {
    const points = corners.map(pin);
    path(c, [...points, points[0]], '#b79bff99', 1, [3, 4]);
    const middle = [points.reduce((s, p) => s + p[0], 0) / points.length, points.reduce((s, p) => s + p[1], 0) / points.length];
    tag(c, middle, '흐름 교차 구역', '#cdb8ff');
  }
  for (const lane of lanes.lanes || []) {
    const [a, b] = lane.p.map(pin), half = lane.width / 2 * scale;
    const observed = lane.kind === 'observed', color = observed ? directionColor(lane.deg) : '#8aa4bd';
    band(c, a, b, half, withAlpha(color, observed ? .09 : .04), null);
    path(c, [a, b], withAlpha(color, observed ? .8 : .5), 1, observed ? [2, 5] : [1, 6]);
    if (finite(lane.deg)) chevrons(c, a, b, lane.deg, withAlpha(color, observed ? .95 : .6), scale);
    if (!observed && Math.hypot(b[0] - a[0], b[1] - a[1]) > 50) {
      tag(c, [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], lane.kind === 'inferred' ? '추정 차로' : '미관측 차로', '#a9bccb');
    }
  }
  for (const divider of lanes.dividers || []) {
    path(c, divider.p.map(pin), divider.kind === 'divider' ? '#e8eef5cc' : '#8aa4bd88', 1.3, [6, 6]);
  }
  for (const conflict of lanes.conflicts || []) {
    const [a, b] = conflict.p.map(pin);
    band(c, a, b, conflict.width / 2 * scale, '#ff5d6c26', '#ff5d6caa', [4, 3]);
    chevrons(c, a, b, conflict.deg, '#ff8b99', scale);
    tag(c, [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], '역방향 흔적', '#ffb3bc');
  }
  for (const center of lanes.centers || []) {
    const [a, b] = center.p.map(pin), candidate = center.status === 'candidate';
    path(c, [a, b], candidate ? '#ffd34daa' : '#ffd34d', candidate ? 1.5 : 2.4, candidate ? [7, 5] : []);
    if (candidate && Math.hypot(b[0] - a[0], b[1] - a[1]) > 40) tag(c, [(a[0] * 2 + b[0]) / 3, (a[1] * 2 + b[1]) / 3], '중앙선 후보', '#ffd34d');
  }
}

function drawPaint(c, pin, data) {
  const paint = data.paint;
  if (!paint || !showLanes) return;
  c.fillStyle = '#ffffffcc';
  for (const p of paint.points || []) { const [x, y] = pin(p); c.fillRect(x - 1.2, y - 1.2, 2.4, 2.4); }
  for (const b of paint.boundaries || []) {
    path(c, b.p.map(pin), b.kind === 'center' ? '#ffd34d' : '#7dff9a', 2.4, b.kind === 'dashed' ? [6, 5] : []);
  }
  if (paint.center) path(c, paint.center.map(pin), '#7dff9a', 1.6, [2, 3]);
}

function drawLaneAlerts(c, pin, data) {
  if (!data.lanes || !flowVisible(data)) return;
  const pulse = .6 + .4 * Math.abs(Math.sin(Date.now() / 260));
  for (const alert of data.lanes.alerts || []) {
    const [x, y] = pin([alert.x, alert.y]), color = alert.kind === 'wrong_way' ? '#ff5d6c' : '#ffbd7a';
    c.strokeStyle = withAlpha(color, pulse);
    c.lineWidth = 2.2;
    c.beginPath();
    c.arc(x, y, 13, 0, 2 * Math.PI);
    c.stroke();
    tag(c, [x, y - 22], alert.text + ' #' + alert.id, color);
  }
}

function laneSummary(lanes) {
  const s = lanes.stats || {};
  const parts = ['차량 흔적 ' + fixed(s.path_m, 0) + ' m(이동 물체 ' + (s.vehicles || 0) + '개' +
    (lanes.memory ? ' · 이전 주행 기억 ' + fixed(lanes.memory.path_m, 0) + ' m 포함' : '') + ')'];
  const kinds = [['관측', s.lanes_observed], ['추정', s.lanes_inferred], ['미관측', s.lanes_unobserved]].filter(([, n]) => n);
  parts.push(kinds.length ? '차로 ' + kinds.map(([k, n]) => k + ' ' + n).join('·') : '아직 차로를 정할 흔적이 부족해요');
  const centers = [['확정', s.centers_certain], ['규칙', s.centers_rule], ['후보', s.centers_candidate]].filter(([, n]) => n);
  if (centers.length) parts.push('중앙선 ' + centers.map(([k, n]) => k + ' ' + n).join('·'));
  if (s.widths?.length) parts.push('차로 폭 ' + s.widths.map(w => fixed(w, 2)).join('/') + ' m');
  if (finite(lanes.first_lane_s)) parts.push('첫 차로 ' + fixed(lanes.first_lane_s, 1) + ' s');
  return parts.join(' · ');
}

function laneEgo(lanes) {
  const ego = lanes.ego;
  if (!ego) return '';
  const offset = finite(ego.offset_m) ? (Math.abs(ego.offset_m) < .05 ? ' · 차로 중앙' :
    ' · 중앙에서 ' + (ego.offset_m > 0 ? '왼쪽 ' : '오른쪽 ') + fixed(Math.abs(ego.offset_m), 2) + ' m') : '';
  const label = {observed: '다른 차가 지나간 차로', inferred: '우측통행 규칙으로 추정한 차로', unobserved: '방향을 아직 모르는 미관측 차로',
                 junction: '흐름 교차 구역 안', outside: '추론한 차로 밖', none: '아직 흔적이 없는 도로'}[ego.status] || ego.status;
  return '<b>내 차로</b> ' + label + offset + (ego.direction_ok === false ? ' · 진행 방향 반대!' : '');
}

function laneDrive(lanes) {
  const drive = lanes.drive;
  if (!drive) return '';
  const side = value => (value > 0 ? '왼쪽 ' : '오른쪽 ') + fixed(Math.abs(value), 2) + ' m';
  const kinds = {paint: 'LiDAR가 본 차선 도색', observed: '다른 차가 지나간 차로', inferred: '우측통행 규칙으로 추정한 차로', unobserved: '미관측 차로'};
  let text;
  if (drive.mode === 'map') {
    text = '<b>주행</b> 비교 시험 · 지도 경로만 따라가요(흐름 차선은 표시만)';
  } else if (drive.active) {
    text = '<b>주행</b> 흐름 차선 중심을 따라가는 중(' + (kinds[drive.kind] || drive.kind) + ')' +
      (Math.abs(drive.shift_m) >= .01 ? ' · 지도 경로보다 ' + side(drive.shift_m) + ' 보정' : '');
  } else {
    text = '<b>주행</b> 지금은 지도 경로 그대로' + (drive.kind === 'disagree' ? '(흐름 차선과 1 m 넘게 달라 보정 안 함)' : '(흐름 차선 없음 · 회전·교차 구역)');
  }
  if (finite(drive.map_offset_m) && drive.map_offset_m) text += ' · 시험용 지도 오차 ' + side(drive.map_offset_m);
  if (finite(drive.truth_error_m)) text += ' · <b>평가</b> 정답 차로 중심에서 ' + side(drive.truth_error_m);
  return text;
}

function laneEvaluation(lanes) {
  const e = lanes.evaluation;
  if (!e) return '';
  const cm = value => finite(value) ? fixed(value * 100, 1) + ' cm' : '—';
  const parts = ['차로 중심 오차 ' + cm(e.lane_center_error_m) + '(90% ' + cm(e.lane_center_error_p90_m) + ')'];
  if (finite(e.center_line_error_m)) parts.push('중앙선 오차 ' + cm(e.center_line_error_m));
  const candidates = (e.candidates || []).filter(c => finite(c.error_m));
  if (candidates.length) parts.push('중앙선 후보 ' + candidates.length + '개 중 정답 근처 ' + candidates.filter(c => c.error_m < .5).length + '개');
  if (finite(e.map_lanes)) parts.push('지도 차로 ' + e.map_lanes + '개 중 ' + e.map_lanes_found + '개 확인');
  if (e.wrong_direction_lanes) parts.push('방향 틀린 차로 ' + e.wrong_direction_lanes + '개');
  return '<b>평가</b>(지도 정답과 비교 · 추론에는 미사용) ' + parts.join(' · ');
}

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

const stages = ['road','signal','gate','ramp','deck'];
const stageNames = ['교차로','마트 신호','차단봉','내리막','후진 주차'];
// 화면의 시점까지만 사용한다. 주행 제어·센서 입력과 분리된 재생 및 실시간 진단.
function observationReport(data) {
  const j=data.journey, snow=data.evaluation?.snow;
  if(j?.stage==='signal'){
    const n=j.color==='green'?Math.min(3,j.green||0):0;
    const flow={green:'앞차 이동',red:'교차 차량 이동'}[j.estimate] || '판단 보류';
    return [
      ['LiDAR · 배경판', j.panel>0?j.panel+'점':'찾는 중','위치 확인용',j.panel>0?1:0],
      ['카메라 · 녹색',n+' / 3',n===3?'연속 확인 완료':'연속 확인 대기',n/3],
      j.cross_hold===undefined?['교통 흐름 · 참고',flow,'출발 결정에 미사용',null]:
        ['교차 차량 확인',j.cross_hold?'출발 보류':j.permitted?'출발 허용':'감시 중',
         j.cross_objects?('LiDAR 물체 '+j.cross_objects.length+' · 이동 '+j.cross_objects.filter(o=>o.moving).length+
                          (j.cross_objects.some(o=>o.hold)?' · 경로 진입 예상':'')):'이동 감지 시 출발 보류',null,j.cross_hold]];
  }
  if(j?.stage==='gate'){
    const n=j.groups.filter(v=>v>=2).length;
    return [['진로를 막는 점',j.hits+'점','차단봉 높이에서 검사',null],
            ['봉 너머 관측',n+' / 4','확인한 구역',n/4],
            ['통과 판단',j.clear?'공간 확인':'확인 중','연속 관측 필요',j.clear?1:0]];
  }
  if(j?.stage==='deck'){
    const e=j.error?.edge_m;
    if(e && [e.low_s,e.high_s,e.back,e.aisle].every(finite)){
      const cm=v=>fixed(100*v,2)+' cm';
      return [['통로 쪽',cm(e.aisle),'차체 모서리 기준',null],
        ['뒤쪽',cm(e.back),'주차면 끝까지',null],
        ['양옆 중 좁은 쪽',cm(Math.min(e.low_s,e.high_s)),'주차선까지',null]];
    }
    if(j.sensor_parking)return [
      ['찾은 기둥',j.pillars+'개','차량 위치와 방향 추정',null],
      ['차량 사이 폭',j.gap?fixed(j.gap,2)+' m':'탐색 중','LiDAR 관측값',null],
      ['후진 회전 반경',j.radius?fixed(j.radius,2)+' m':'선택 전',j.blocked?'센서·장애물 확인 중':'경로별 여유 비교',null]];
    const b=j.bays.find(b=>b.status==='selected');
    return [['탐색한 주차면',j.bays.filter(v=>v.status!=='unknown').length+' / '+j.bays.length,'점유 또는 빈자리 확인',null],
      ['선택한 주차면',b?b.id+'번':'탐색 중','바닥 관측 '+(b?.cells??'—')+' / 9',b?b.cells/9:null],
      ['후진 상태',j.error?'주차 완료':j.blocked?'확인 필요':j.phase==='reverse'?'후진 중':'준비 중','장애물 및 센서 확인',null]];
  }
  if(j||(!snow&&!data.paint))return [];
  const windowRows=[];
  // 이진 탐색으로 재생 위치를 찾고, 저장 기록의 미래 시점은 제외한다.
  let lo=0,hi=samples.length;
  while(lo<hi){const k=(lo+hi)>>1;if(samples[k].sim_s<=data.sim_s)lo=k+1;else hi=k;}
  for(let k=lo-1;k>=0 && samples[k].sim_s>data.sim_s-1;k--){
    if(samples[k].run_id===data.run_id && samples[k].paint)windowRows.push(samples[k].paint);
  }
  const seen=windowRows.filter(p=>['one','both'].includes(p.status)).length;
  const total=windowRows.length;
  const cards=[];
  if(data.paint)cards.push(['최근 1초 · 차선',total?seen+' / '+total:'—','한쪽 이상 잡힌 표본',total?seen/total:null]);
  if(snow?.snow_points>0 && finite(snow.removed_snow_points)){
    const rate=snow.removed_snow_points/snow.snow_points;
    cards.push(['합성 눈 제거율',fixed(rate*100,1)+'%',finite(snow.radius_scale)?'누적 · 검색 반경 ×'+fixed(snow.radius_scale,2):'주행 시작부터 누적',rate]);
    if(finite(snow.removed_scene_points)){
      const removed=snow.removed_scene_points+snow.removed_snow_points;
      const loss=removed?snow.removed_scene_points/removed:null;
      cards.push(['제거점 중 눈 이외',loss===null?'—':fixed(loss*100,1)+'%','누적 · 낮을수록 좋음',loss,true]);
    }
  }
  return cards;
}
function showObservation(data){
  const host=byId('observations'), cards=observationReport(data);
  host.hidden=!cards.length;
  const key=JSON.stringify(cards);
  if(host.dataset.key===key)return;
  host.dataset.key=key;
  while(host.children.length>cards.length)host.lastChild.remove();
  cards.forEach(([label,value,hint,ratio,warn],i)=>{
    let card=host.children[i];
    if(!card){
      card=document.createElement('div');
      for(const tag of ['span','b','small','i'])card.append(document.createElement(tag));
      host.append(card);
    }
    const [name,num,desc,bar]=card.children;
    name.textContent=label;num.textContent=value;desc.textContent=hint;
    card.classList.toggle('loss',!!warn);
    bar.hidden=!finite(ratio);
    if(finite(ratio))bar.style.setProperty('--fill',Math.max(0,Math.min(100,ratio*100))+'%');
  });
}
function setupHighlights(rows,slider){
  const marks=byId('highlights');
  if(!rows.some(r=>r.journey))return;
  const keys=[['양쪽 차선',r=>r.paint?.status==='both'],
    ['첫 제동',r=>!r.journey && r.decision?.active && r.ego?.brake>0],
    ['가림 감속',r=>!r.journey && r.reason==='정차 물체 옆 가려진 구간에 감속 접근'],
    ['급진입 제동',r=>!r.journey && r.reason==='정차 물체 옆에서 차로 쪽으로 빠르게 접근' && r.ego?.brake>0],
    ['적색',r=>r.journey?.color==='red'],
    ['차선 보정',r=>r.journey?.lane_source==='paint'&&Math.abs(r.journey.lane_shift_m)>.005],
    ['녹색 대기',r=>r.journey?.color==='green'&&r.journey.green>=3&&r.journey.cross_hold],
    ['녹색 확인',r=>r.journey?.color==='green'&&r.journey.green>=3&&r.journey.permitted!==false],
    ['봉 통과 가능',r=>r.journey?.clear],
    ['주차 결과',r=>r.journey?.error]];
  const moments=keys.map(([label,fn])=>[label,rows.findIndex(fn)]).filter(([,k])=>k>=0);
  for(const [label,k] of moments.sort((a,b)=>a[1]-b[1])){
    const b=document.createElement('button');b.type='button';
    b.textContent=label+'  '+fixed(rows[k].sim_s,2)+'s';
    b.onclick=()=>{slider.value=k;slider.dispatchEvent(new Event('input'));};
    marks.append(b);
  }
  marks.hidden=!marks.children.length;
}

function journeyView(data) {
  const j = data.journey;
  const idx = stages.indexOf(j?.stage || 'road');
  const nav = byId('journey');
  nav.hidden = !data.metadata?.scenario?.journey && !j;
  document.body.classList.toggle('late', !!j);
  if (!nav.children.length) {
    stageNames.forEach((name, i) => {
      const btn = document.createElement('button');
      btn.textContent = name;
      btn.onclick = () => {
        const range = byId('archive');
        range.value = btn.dataset.index;
        range.dispatchEvent(new Event('input'));
      };
      nav.append(btn);
    });
  }
  Array.from(nav.children).forEach((b,i) => {
    b.classList.toggle('past', i<idx);
    b.setAttribute('aria-current', i===idx?'step':'false');
    b.disabled = b.dataset.index===undefined;
  });
  byId('insight').hidden = byId('map-key').hidden = !j;
  byId('route-key').hidden = j?.stage==='deck';
  const labels = document.querySelectorAll('.readout div');
  const unit = (n,label,value,suffix) => {
    labels[n].firstElementChild.textContent=label;
    labels[n].lastElementChild.textContent=suffix;
    if(value!=null) labels[n].querySelector('strong').textContent=value;
  };
  unit(1,'목표 속도',null,'km/h'); unit(2,'브레이크 명령',null,'%');
  if (!j) {text('headline','');text('why','');return;}
  text('scenario','용암 교차로  →  용암마트 지하 주차장' + (j.outdoor_snow ?
    ' · 합성 눈 · 필터 ' + (data.evaluation?.snow?.mode === 'hybrid' ? '켬' : '끔') : ''));

  const show = (headline,why,key) => {
    text('headline',headline); text('why',why); text('map-key',key);
  };
  const dist = d => fixed(Math.max(0,d));
  if(j.stage==='signal'){
    const lamp = {red:'적색',green:'녹색',yellow:'황색'}[j.color] || '미확인';
    const guess = {red:'교차 차량 이동 중 · 적색 추정',green:'앞차 출발 관측 · 신호색은 카메라에서 확인',unknown:'교통 흐름만으로는 신호 판단 보류'};
    const assist = {paint:'양쪽 차선 확인',memory:'직전 차선 유지',map:'지도 경로'}[j.lane_source];
    const signalTitle = j.lane_source && j.gap>30 ? '마트 앞 직선 · '+assist : j.cross_hold && j.color==='green' ? '녹색 · 교차 차량 통과 대기' : j.color==='green'
      ? (j.green>=3?'녹색 3회 확인 · 출발 허용':'녹색 확인 중 · '+j.green+'/3')
      : j.color==='red'?'적색 확인 · 정지선 앞 대기':j.color==='yellow'?'황색 확인':(guess[j.estimate] || '신호등 위치 확인 중');
    show(signalTitle, (assist && j.gap>19 ? '조향 경로 보정 '+fixed(100*Math.abs(j.lane_shift_m),1)+' cm　':'')+(j.motion?'관측 속도 '+fixed(Math.abs(j.motion[2])*3.6)+' km/h  ·  ':'')+
      (j.lane_source && j.gap>19?'양쪽 차선이 3회 연속 일치할 때만 보정합니다.':j.cross_hold===undefined?'LiDAR로 신호등 위치를 찾고 카메라로 녹색을 3회 연속 확인하면 출발합니다.':
        '녹색 3회 확인 후에도 교차 차량이 이동하면 출발을 보류합니다.'),
      '흰 점선  정지선'+(j.motion?'　주황 원  이동 관측':''));
    unit(1,'정지선까지',dist(j.gap),'m');unit(2,'카메라 판독',lamp,j.color==='green'?Math.min(3,j.green)+'/3':'');
  } else if(j.stage==='gate'){
    const groups = j.groups.filter(n=>n>=2).length;
    show(j.clear?'차단봉 통과 공간 확인':j.hits>=3?'차단봉 감지 · 진입 대기':'차단봉 통과 공간 확인 중',
         j.clear?'봉 너머 네 구역에 광선이 연속으로 도달해 출발을 허용했습니다.':'가로막는 점이 줄고 네 구역 모두에서 봉 너머가 보여야 출발합니다.',
         '가로선  차단봉 위치');
    unit(1,'차단봉까지',j.gap<0?'통과':dist(j.gap),j.gap<0?'':'m');
    if(j.hits>=3 && !j.clear) unit(2,'길을 막는 반사점',j.hits,'점');
    else unit(2,j.clear?'통과 확인 시점':'봉 너머 관측',groups,'/ 4구역');
  } else if(j.stage==='ramp'){
    show('지하 주차층으로 이동','경사로를 따라 내려가며 오른쪽 주차칸 탐색을 준비합니다.','흰 화살표  내 차');
    unit(1,'노면 경사 추정',fixed(j.grade),'%');
  } else {
    const selected = j.bays.find(b=>b.status==='selected');
    const n = j.sensor_parking?'LiDAR 후진주차':selected ? '오른쪽 '+selected.id+'번 칸' : '오른쪽 주차칸';
    show(n+' · '+(data.finished?data.phase:data.reason),
      j.error?'차체 중심이 주차칸 중심에서 옆으로 '+fixed(100*j.error.center_m)+' cm 벗어났습니다.':
      selected?'바닥 9구역을 모두 확인해 선택한 칸입니다. 후진 중에는 후방 장애물을 계속 확인합니다.':
      j.sensor_parking?'기둥을 기준으로 위치를 추정하고, 차량 사이의 빈 공간을 찾습니다.':
      '주차선 안쪽의 바닥이 보이는지, 차량이나 기둥이 있는지 확인합니다.',
      '민트  선택　회색  미확인　주황  장애물　흰색  내 차　파란 점선  이동 기록');
    if(j.sensor_parking&&!j.error)unit(1,'차량 사이 폭',j.gap?fixed(j.gap,2):'—','m');
    else unit(1,j.error?'방향 오차':'선택한 칸',j.error?fixed(j.error.yaw_deg,2):selected?.id || '—',j.error?'°':'번');
    unit(2,j.error?'최소 경계 여유':'확인한 바닥',j.error?fixed(j.error.line_margin_m*100):selected?.cells ?? '—',j.error?'cm':'/ 9구역');
  }
}

function journeyMap(c,pin,scale,data){
  const j=data.journey;
  if(!j) return;
  if(j.stage==='signal'||j.stage==='gate'){
    const signal = j.stage==='signal';
    const [x,y]=signal?j.stop:j.gate;
    path(c,[pin([x,y-1.75]),pin([x,y+1.75])],signal?'#eee':j.clear?colors.point:colors.warning,3,signal?[5,4]:[]);
    if(j.cross_objects){
      // 12/16 보완: LiDAR로 나눈 교차 차량(물체별 상자·속도 화살표). 주황 = 우리 경로에 들어오거나 위에 있어 보류
      const [bx0,by0,bx1,by1]=j.cross_band;
      const band=[[bx0,by0],[bx1,by0],[bx1,by1],[bx0,by1]].map(pin);
      path(c,[...band,band[0]],'#75aaff55',1,[3,4]);
      for(const o of j.cross_objects){
        const [x0,y0,x1,y1]=o.box;
        const ps=[[x0,y0],[x1,y0],[x1,y1],[x0,y1]].map(pin);
        const color=o.hold?colors.warning:o.moving?'#7fd8ff':'#5f8796';
        path(c,[...ps,ps[0]],color,o.hold?2.6:o.moving?1.8:1);
        if(o.moving&&o.v){
          const cx=(x0+x1)/2, cy=(y0+y1)/2;
          path(c,[pin([cx,cy]),pin([cx+o.v[0]*1.5,cy+o.v[1]*1.5])],color,2);
        }
        if(o.moving||o.hold){
          const [lx,ly]=pin([x1,Math.min(y0,y1)]);
          c.fillStyle=color;c.font='bold 12px system-ui';
          c.fillText((o.speed!=null?fixed(o.speed*3.6)+' km/h':'새 물체')+(o.hold?' · 보류':''),lx+4,ly-3);
        }
      }
    }
    if(j.motion && !j.cross_objects){
      c.strokeStyle=colors.warning;c.lineWidth=2;
      c.beginPath();c.arc(...pin(j.motion),1.95*scale,0,Math.PI*2);c.stroke();
    }
  }
  if(!j.bays)return;
  const trail=samples.filter(s=>s.sim_s<=data.sim_s && s.sim_s>=data.sim_s-22 && s.ego?.y>38);
  path(c,trail.map(s=>pin([s.ego.x,s.ego.y])),colors.path,2,[4,4]);
  for(const b of j.bays){
    const color={selected:colors.point,blocked:colors.warning,free:'#81b5ff',unknown:'#587084'}[b.status];
    const ps = b.corners.map(pin);
    path(c,[...ps,ps[0]],color,b.status==='selected'?2.4:1.2);
    c.fillStyle=color+(b.status==='selected'?'35':'10');c.fill();
    const [x,y]=pin(b.center);
    c.fillStyle=color;c.font='bold 13px system-ui';c.fillText(b.id,x-4,y+4);
  }
  const [a,b,offset]=j.size;
  c.save();c.translate(...pin([data.ego.x,data.ego.y]));c.rotate(data.ego.yaw*Math.PI/180);
  c.translate(offset*scale,0);c.fillStyle='#173353';c.strokeStyle='#eef6ff';c.lineWidth=1.8;
  c.beginPath();c.roundRect(-a*scale,-b*scale,2*a*scale,2*b*scale,5);c.fill();c.stroke();c.restore();
}

function worldBounds(data) {
  if(data.journey){
    const {x,y}=data.ego;
    if(data.journey.sensor_parking)return [x-12,x+12,y-10,y+10];
    if(data.journey.bays){
      const [u,v]=data.journey.bays[2].center;
      return [u-10,u+20,v-12,v+12];
    }
    const r=data.journey.stage==='signal'?24:16;
    return [x-r*1.55,x+r,y-r*.75,y+r*.75];
  }
  // 도색 차선 시연: 내 차 주변 40 m만 확대해 차선이 잘 보이게 한다.
  if (data.paint && Number.isFinite(data.ego?.x)) return [data.ego.x - 18, data.ego.x + 18, data.ego.y - 20, data.ego.y + 20];
  const full = data.metadata?.overview_routes?.flat() || [];
  if (data.metadata?.scenario?.bounds) return data.metadata.scenario.bounds;
  const route = full.length ? full : data.route || [];
  if (!route.length) return [-15, 15, -20, 20];
  return [Math.min(...route.map(p => p[0])) - 12, Math.max(...route.map(p => p[0])) + 12,
          Math.min(...route.map(p => p[1])) - 8, Math.max(...route.map(p => p[1])) + 8];
}

// ---- 운전자 시점: LiDAR로 인식한 차선(빛나는 선)과 주변 차량(입체 상자) ----
const snowFlakes = Array.from({length: 260}, (_, i) => [((i * 7919) % 1000) / 1000, ((i * 104729) % 1000) / 1000, .5 + ((i * 31) % 10) / 10]);

function drawDriver(data) {
  const canvas = byId('driver');
  canvas.hidden = !data.paint || !showLanes || data.metadata?.scenario?.manual_crosswalk;
  if (canvas.hidden) return;
  const {c, w, h} = surface('driver');
  const ego = data.ego || {};
  const sky = c.createLinearGradient(0, 0, 0, h);
  sky.addColorStop(0, '#0d1f33'); sky.addColorStop(.36, '#1f3a55'); sky.addColorStop(.40, '#152637'); sky.addColorStop(1, '#070c14');
  c.fillStyle = sky; c.fillRect(0, 0, w, h);
  if (!finite(ego.x)) return;
  const yaw = (ego.yaw || 0) * Math.PI / 180, hx = Math.cos(yaw), hy = Math.sin(yaw);
  const ground = finite(ego.z) ? ego.z : 0, camH = 1.5, f = w / (2 * Math.tan(30 * Math.PI / 180)), horizon = h * .38;
  // 세계 좌표 → 화면: 앞(a), 왼쪽(l), 높이(u)
  const local = (x, y, z = ground) => { const dx = x - ego.x, dy = y - ego.y; return [dx * hx + dy * hy + 1.2, dx * hy - dy * hx, z - ground]; };
  const screen = ([a, l, u]) => [w / 2 - f * l / a, horizon + f * (camH - u) / a];
  const near = 1.5;
  const segment = (p, q, color, width, glow) => {
    let A = local(...p), B = local(...q);
    if (A[0] < near && B[0] < near) return;
    if (A[0] < near || B[0] < near) { const t = (near - A[0]) / (B[0] - A[0]), M = A.map((v, i) => v + t * (B[i] - v)); if (A[0] < near) A = M; else B = M; }
    const [x0, y0] = screen(A), [x1, y1] = screen(B);
    c.save(); c.strokeStyle = color; c.lineWidth = width; c.shadowColor = color; c.shadowBlur = glow; c.lineCap = 'round';
    c.beginPath(); c.moveTo(x0, y0); c.lineTo(x1, y1); c.stroke(); c.restore();
  };
  const paint = data.paint;
  // 인식한 내 차로 바닥을 은은하게 칠한다(양쪽 차선이 보일 때).
  if (paint.status === 'both' && paint.center && finite(paint.width_m)) {
    const [[x0, y0], [x1, y1]] = paint.center, len = Math.hypot(x1 - x0, y1 - y0) || 1;
    const nx = -(y1 - y0) / len * paint.width_m / 2, ny = (x1 - x0) / len * paint.width_m / 2;
    const quad = [[x0 + nx, y0 + ny], [x1 + nx, y1 + ny], [x1 - nx, y1 - ny], [x0 - nx, y0 - ny]].map(([x, y]) => local(x, y));
    if (quad.every(q => q[0] > near)) {
      const g = quad.map(screen); const grad = c.createLinearGradient(0, g[1][1], 0, h);
      grad.addColorStop(0, '#35e7ff00'); grad.addColorStop(1, '#35e7ff33');
      c.fillStyle = grad; c.beginPath(); g.forEach((p, i) => i ? c.lineTo(...p) : c.moveTo(...p)); c.closePath(); c.fill();
    }
  }
  // 인식한 차선: 점선은 3 m 칠·5 m 띄움으로 원근에 맞춰 그린다.
  for (const b of paint.boundaries || []) {
    const [[x0, y0], [x1, y1]] = b.p, len = Math.hypot(x1 - x0, y1 - y0) || 1;
    const color = b.kind === 'center' ? '#ffc94d' : '#35e7ff';
    const width = Math.max(2, w / 260);
    if (b.kind === 'dashed') {
      for (let s = 0; s < len; s += 8) {
        const e = Math.min(len, s + 3);
        segment([x0 + (x1 - x0) * s / len, y0 + (y1 - y0) * s / len], [x0 + (x1 - x0) * e / len, y0 + (y1 - y0) * e / len], color, width * 1.6, 18);
      }
    } else if (b.kind === 'center') {
      const nx = -(y1 - y0) / len * .15, ny = (x1 - x0) / len * .15;
      segment([x0 + nx, y0 + ny], [x1 + nx, y1 + ny], color, width, 14);
      segment([x0 - nx, y0 - ny], [x1 - nx, y1 - ny], color, width, 14);
    } else segment([x0, y0], [x1, y1], color, width * 1.6, 18);
  }
  // 내 차로 중심(가는 점선)
  if (paint.center) {
    const [[x0, y0], [x1, y1]] = paint.center;
    for (let t = 0; t < 1; t += .1) segment([x0 + (x1 - x0) * t, y0 + (y1 - y0) * t], [x0 + (x1 - x0) * (t + .04), y0 + (y1 - y0) * (t + .04)], '#7dff9a88', 1.5, 6);
  }
  // LiDAR가 본 도색 반사점
  c.fillStyle = '#e9fbff';
  for (const [x, y] of paint.points || []) {
    const q = local(x, y); if (q[0] < near) continue;
    const [sx, sy] = screen(q); const r = Math.max(.6, 3 / q[0] * 3);
    c.globalAlpha = .4; c.fillRect(sx - r / 2, sy - r / 2, r, r);
  }
  c.globalAlpha = 1;
  // 주변 차량: 입체 상자 + 거리
  const risk = new Set(data.decision?.ids || []);
  const items = [];
  for (const t of data.tracks || []) {
    const box = t.display_boxes?.[0];
    const moving = Math.hypot(t.vx || 0, t.vy || 0) >= 1;
    if (!box || (!moving && !risk.has(t.id))) continue;
    const [cx, cy] = box.center, [ex, ey] = box.extent, by = box.yaw * Math.PI / 180;
    if (Math.max(ex, ey) < .3) continue;
    const q = local(cx, cy); if (q[0] < 3 || q[0] > 60) continue;
    items.push({t, cx, cy, ex: Math.max(ex, .5), ey: Math.max(ey, .4), by, a: q[0], top: Math.max(1.2, (t.hi?.[2] ?? 1.5) - ground)});
  }
  items.sort((p, q) => q.a - p.a);
  for (const it of items) {
    const color = risk.has(it.t.id) && data.decision?.active ? '#ff5d6c' : it.a < 15 ? '#7dff9a' : '#7fd8ff';
    const cs = Math.cos(it.by), sn = Math.sin(it.by);
    const base = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([i, j]) => [it.cx + i * it.ex * cs - j * it.ey * sn, it.cy + i * it.ex * sn + j * it.ey * cs]);
    const pts = [...base.map(([x, y]) => local(x, y, ground)), ...base.map(([x, y]) => local(x, y, ground + it.top))];
    if (pts.some(p => p[0] < near)) continue;
    const s = pts.map(screen);
    c.save(); c.strokeStyle = color; c.lineWidth = 1.6; c.shadowColor = color; c.shadowBlur = 10;
    c.fillStyle = color + '14';
    c.beginPath(); [4, 5, 6, 7].forEach((k, i) => i ? c.lineTo(...s[k]) : c.moveTo(...s[k])); c.closePath(); c.fill();
    for (const [i, j] of [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]]) { c.beginPath(); c.moveTo(...s[i]); c.lineTo(...s[j]); c.stroke(); }
    c.restore();
    const topY = Math.min(...s.map(p => p[1])), leftX = Math.min(...s.map(p => p[0]));
    c.font = `${Math.max(10, Math.min(15, 240 / it.a))}px system-ui`; c.fillStyle = color;
    c.fillText(Math.round(it.a - 1.2) + ' m', leftX, topY - 5);
  }
  // 눈 시연이면 눈송이
  if (data.metadata?.scenario?.snow_mode && (!data.journey || data.journey.outdoor_snow)) {
    const tt = Date.now() / 1000; c.fillStyle = '#ffffffb0';
    for (const [u, v, s] of snowFlakes) { const x = ((u + Math.sin(tt * .3 + v * 9) * .01) % 1) * w, y = ((v + tt * .08 * s) % 1) * h; c.fillRect(x, y, s * 1.6, s * 1.6); }
  }
  // 상태 글자
  const status = {both: '양쪽 차선 인식', one: '한쪽 차선 인식', none: '차선 찾는 중'}[paint.status] || '';
  c.font = '12px system-ui'; c.fillStyle = '#cfe9ff'; c.fillText(status + (finite(paint.offset_m) ? ' · 차로 가운데에서 ' + fixed(Math.abs(paint.offset_m), 2) + ' m' : ''), 14, h - 14);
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
  drawLanes(c, pin, scale, data);
  const mapRoute = data.lanes?.drive?.map_route;
  if (mapRoute?.length && showLanes) path(c, mapRoute.map(pin), '#a9bccb99', 1.6, [5, 5]);
  path(c, (data.route || []).map(pin), colors.path, 2.8);
  const paintOnly = data.paint && !data.metadata?.scenario?.manual_crosswalk;
  for (const [x, y, z] of data.points || []) {
    const [px, py] = pin([x, y]);
    if (paintOnly && z <= 1.2) continue;
    c.fillStyle = paintOnly ? '#88f0de55' : z > 1.2 ? '#88f0de' : '#4a99a2';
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
  const vehicleBoxes = data.vehicle_boxes || {};
  const tracks = data.tracks || [];
  const trackIds = new Set(tracks.map(track => track.id));
  const heldVehicles = Object.keys(vehicleBoxes).map(Number).filter(id => !trackIds.has(id)).map(id => ({id}));
  for (const track of [...tracks, ...heldVehicles]) {
    const focused = ids.has(track.id);
    const snowMode = data.metadata?.scenario?.snow_mode;
    const vehicleBox = vehicleBoxes[track.id];
    const boxes = vehicleBox ? [vehicleBox] : track.display_boxes;
    if (!vehicleBox && !focused && (track.hits || 0) < (snowMode ? 3 : 2)) continue;
    // 도색 차선 시연에서는 움직이는 물체만 남긴다(건물·볼라드 상자 숨김).
    if (paintOnly && !focused && !vehicleBox && Math.hypot(track.vx || 0, track.vy || 0) < 1) continue;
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
  const approaching = decision.approach_box;
  if (approaching && !ids.has(approaching.id)) {
    const [x, y] = pin(approaching.lo), [xx, yy] = pin(approaching.hi);
    c.strokeStyle = '#ffd27a';
    c.lineWidth = 2.1;
    c.strokeRect(x, y, Math.max(5, xx - x), Math.max(5, yy - y));
  }
  journeyMap(c,pin,scale,data);
  drawPaint(c, pin, data);
  drawLaneAlerts(c, pin, data);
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

const turnMessages = {
  occluded: ['북쪽 시야 가림 · 미리 감속', '맞은편 접근로가 가려져 교차로에 들어가기 전에 속도를 줄이는 중'],
  approaching: ['LiDAR가 접근 물체 확인', '노란 박스 · 물체의 이동 방향을 확인하는 중'],
  braking: ['경로와 겹칠 위험 · 제동', '분홍 박스 · 차량의 예정 경로에 들어올 물체'],
  passed: ['물체 통과 확인 · 좌회전 속도 회복', 'LiDAR에서 접근 물체가 교차 구간을 빠져나간 것을 확인'],
};

function render(data) {
  if (run !== data.run_id && !replay) {
    samples = liveRows;
  }
  run = data.run_id;
  last = data;
  const ego = data.ego || {}, evaluation = data.evaluation || {};
  const scenario = data.journey ? {} : data.metadata?.scenario;
  const indoor = data.journey && !data.journey.outdoor_snow;
  const snow = indoor ? null : evaluation.snow;
  if (indoor) snowBefore = false;
  const filterMode = snow?.mode || scenario?.snow_mode;
  const command = evaluation.motorcycle_command_kmh;
  const label = scenario?.title || '시연 준비 중';
  const details = [];
  if (evaluation.demo_step) details.push(evaluation.demo_step);
  const coverage = evaluation.forward_lidar_coverage;
  if (coverage) {
    const zone = {left: '왼쪽', center: '가운데', right: '오른쪽'};
    const ages = Object.entries(coverage.ages_s || {}).map(([key, age]) =>
      zone[key] + ' ' + (finite(age) ? fixed(age * 1000, 0) + 'ms' : '미관측'));
    if (ages.length) details.push('전방 관측 ' + ages.join(' / '));
  }
  if (scenario?.demo === 'motorcycle') {
    if (scenario.algorithm === 'reactive') details.push('기존 방식');
    if (scenario.algorithm === 'occlusion') details.push('가려진 곳을 고려해 감속');
    if (command > 0) details.push('설정 ' + command + ' km/h');
  }
  if (filterMode) {
    const snowPercent = snow ? snow.fraction : scenario.snow_fraction;
    details.push(snow?.optical_profile ? '합성 눈 · 광학 모델' : '합성 눈 ' + fixed(snowPercent * 100, 0) + '%');
    details.push(filterMode === 'hybrid' ? '눈 필터 켬' : '눈 필터 끔');
  }
  text('scenario', [label, ...details].join(' · '));
  const preview = evaluation.snow_preview;
  const filtered = filterMode === 'hybrid';
  const stale = finite(data.wall_epoch_s) && Date.now() / 1000 - data.wall_epoch_s > 2;
  byId('snow-compare').hidden = !preview;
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
  const turnStage = data.decision?.turn_stage;
  const turnMessage = data.finished ? null : turnMessages[turnStage];
  const turnStatus = byId('turn-status');
  turnStatus.hidden = !turnMessage;
  if (turnMessage) {
    turnStatus.dataset.stage = turnStage;
    text('turn-title', turnMessage[0]);
    text('turn-detail', turnMessage[1]);
  }
  const probes = data.decision?.probes || [];
  byId('probe-legend').hidden = !probes.length;
  const lanes = data.lanes, paint = data.paint;
  const paintEnabled = Boolean(paint || scenario?.paint_lanes);
  const simple = paintEnabled && !scenario?.manual_crosswalk;
  const flow = Boolean(lanes) && flowVisible(data);
  byId('map').classList.toggle('tall', Boolean(scenario?.flow_lanes && !scenario?.manual_crosswalk));
  byId('lane-control').hidden = !lanes && !paintEnabled;
  for (const key of document.querySelectorAll('.lane-key')) key.hidden = !flow;
  for (const key of document.querySelectorAll('.paint-key')) key.hidden = !paint || !showLanes;
  for (const key of document.querySelectorAll('.simple-hide')) key.hidden = simple;
  byId('map-offset-legend').hidden = !showLanes || !lanes?.drive?.map_route?.length;
  byId('truth-legend').hidden = !(lanes || paint) || !showLanes || !showTruth;
  // 도색 시연: [차선 인식] [흐름 차선(보조)] [지도 정답] / 흐름 시연: [흐름 차선] [차량 흔적] [지도 정답]
  text('lane-show', paintEnabled ? '차선 인식' : '흐름 차선');
  text('lane-heat', paintEnabled ? '흐름 차선(보조)' : '차량 흔적');
  byId('lane-show').setAttribute('aria-pressed', String(showLanes));
  byId('lane-heat').setAttribute('aria-pressed', String(paintEnabled ? showFlow : showHeat));
  byId('lane-truth').setAttribute('aria-pressed', String(showTruth));
  byId('lane-heat').hidden = Boolean(scenario?.manual_crosswalk);
  byId('lane-truth').hidden = Boolean(scenario?.manual_crosswalk);
  byId('lane-heat').disabled = !showLanes || !lanes;
  byId('lane-truth').disabled = !showLanes || !data.metadata?.lane_truth;
  text('lane-status', lanes && flow ? laneSummary(lanes) : '');
  byId('lane-status').hidden = !(lanes && flow);
  const laneAlerts = flow ? lanes?.alerts || [] : [];
  byId('lane-alert').hidden = !laneAlerts.length;
  text('lane-alert', laneAlerts.map(alert => '⚠ ' + alert.text + ' · 후보 #' + alert.id).join('   '));
  const egoText = lanes && flow ? laneEgo(lanes) : '', evaluationText = lanes && flow ? laneEvaluation(lanes) : '';
  byId('lane-ego').hidden = !egoText;
  byId('lane-ego').innerHTML = egoText;
  byId('lane-eval').hidden = !evaluationText;
  byId('lane-eval').innerHTML = evaluationText;
  let driveText = lanes ? laneDrive(lanes) : '';
  const drive = lanes?.drive;
  if (paint && drive) {
    const side = v => (v > 0 ? '왼쪽 ' : '오른쪽 ') + fixed(Math.abs(v), 2) + ' m';
    driveText = '<b>주행</b> ' + (drive.mode === 'map' ? '지도 경로만 따라감(비교 시험)' :
      drive.kind === 'paint' ? '인식한 차선의 가운데를 따라가는 중' : drive.active ? '흐름 차선(보조)으로 따라가는 중' : '차선이 안 보여 지도 경로 사용') +
      (drive.map_offset_m ? ' · 일부러 틀린 지도(' + side(drive.map_offset_m) + ', 회색 점선)' +
        (drive.mode !== 'map' && Math.abs(drive.shift_m) >= .01 ? '를 ' + fixed(Math.abs(drive.shift_m), 2) + ' m 바로잡음' : '') : '');
  }
  byId('lane-drive').hidden = !driveText;
  byId('lane-drive').innerHTML = driveText;
  let paintText = '';
  if (paint) {
    const status = {both: '양쪽 차선 보임', one: '한쪽 차선만 보임', none: '차선 안 보임'}[paint.status] || paint.status;
    paintText = '<b>차선 인식</b> ' + status +
      (finite(paint.width_m) ? ' · 차로 폭 ' + fixed(paint.width_m, 2) + ' m' : '') +
      (finite(paint.offset_m) ? ' · 내 차는 차로 가운데에서 ' + (Math.abs(paint.offset_m) < .05 ? '거의 0 m' :
        (paint.offset_m > 0 ? '왼쪽 ' : '오른쪽 ') + fixed(Math.abs(paint.offset_m), 2) + ' m') : '') +
      (finite(paint.truth_error_m) ? ' <small>(정답과 차이 ' + fixed(Math.abs(paint.truth_error_m) * 100, 0) + ' cm)</small>' : '');
  }
  byId('paint-note').hidden = !paintText;
  byId('paint-note').innerHTML = paintText;
  journeyView(data);
  showObservation(data);
  drawDriver(data);
  drawMap(data);
}

// 시뮬레이터에는 입력을 보내지 않고 브라우저가 받은 관측만 되감는다.
const liveRows = [];
const scrub = byId('archive');
function updateScrub() {
  const end = liveRows.length - 1;
  scrub.hidden = byId('rewind').hidden = end < 0;
  scrub.max = Math.max(0, end);
  if (!pinned) scrub.value = scrub.max;
  byId('resume-live').hidden = !pinned;
  text('resume-live', latest?.finished ? '마지막 장면' : '실시간 복귀');
  text('rewind-info', pinned ? '이전 장면 · ' + fixed(last?.sim_s, 1) + '초' :
       '막대를 끌어 지나온 장면 보기');
  const link = byId('full-record');
  link.hidden = !latest?.finished;
  if (!link.hidden) link.href = '/demo?run=' + encodeURIComponent(latest.run_id);
  const buttons = byId('journey').children;
  for (let i=0; i<buttons.length; i++) {
    const k = liveRows.findIndex(row => (row.journey?.stage || 'road') === stages[i]);
    buttons[i].disabled = k < 0;
    if (k >= 0) buttons[i].dataset.index = k;
    else delete buttons[i].dataset.index;
  }
}
if (!replay) {
  scrub.setAttribute('aria-label','지나온 주행 시점');
  scrub.addEventListener('input', () => {
    const row = liveRows[Number(scrub.value)];
    if (!row) return;
    pinned = row !== liveRows.at(-1);
    render(row);
    updateScrub();
  });
  byId('resume-live').onclick = () => {
    pinned = false;
    render(latest);
    updateScrub();
  };
}
async function live() {
  try {
    const response = await fetch('/api/telemetry', {cache: 'no-store'});
    if (!response.ok) throw new Error();
    latest = await response.json();
    if (latest.run_id !== run) {
      pinned = false;
      liveRows.length = 0;
      samples = [];
    }
    if (latest.ego && finite(latest.sim_s) && latest.sim_s !== liveRows.at(-1)?.sim_s) {
      liveRows.push(latest);
      samples = liveRows;
      if (liveRows.length > 900) {
        liveRows.shift();
        if (pinned) scrub.value = Math.max(0, Number(scrub.value)-1);
      }
    }
    if (!pinned) render(latest);
    updateScrub();
  } catch {
    if (!pinned) text('connection', '연결 끊김');
  }
  setTimeout(live, 200);
}

async function archive() {
  try {
    document.body.classList.add('recording');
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
    journeyView(rows[0]);
    stages.forEach((stage,i)=>{
      const keyMoment = [
        r=>!r.journey && r.decision?.active,
        r=>r.journey?.motion,
        r=>r.journey?.stage==='gate' && r.journey.hits>=3 && r.ego.speed_m_s<.1,
        r=>r.journey?.stage==='ramp' && Math.abs(r.journey.grade)>3,
        r=>r.journey?.phase==='reverse' && r.ego.speed_m_s>.35
      ];
      let k = rows.findIndex(keyMoment[i]);
      if(k<0) k = rows.findIndex(r=>(r.journey?.stage||'road')===stage);
      if(k>=0) byId('journey').children[i].dataset.index=k;
    });
    if (embeddedReplay) {
      if (!samples.length) throw new Error();
      let previous;
      return time => {
        let lo = 0, hi = samples.length - 1;
        while (lo < hi) {
          const mid = (lo + hi) >>> 1;
          if (samples[mid].sim_s < time) lo = mid + 1;
          else hi = mid;
        }
        const row = lo > 0 && time - samples[lo - 1].sim_s <= samples[lo].sim_s - time
          ? samples[lo - 1] : samples[lo];
        if (row && row !== previous) {
          previous = row;
          render(row);
        }
      };
    }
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
    if(rows.some(r=>r.journey)){
      setupHighlights(rows,slider);
      byId('review').hidden=false;
      const button=byId('play');
      let timer;
      function pause(){
        clearInterval(timer);timer=null;
        text('play',Number(slider.value)===rows.length-1?'처음부터 재생':'재생');
      }
      pause();
      slider.addEventListener('input',pause);
      button.onclick=()=>{
        if(timer){pause();return;}
        let k=Number(slider.value);
        if(k===rows.length-1) k=0;
        const start=performance.now(), t=rows[k].sim_s;
        text('play','일시정지');
        const step=()=>{
          const now=t+(performance.now()-start)/1000;
          while(k+1<rows.length && rows[k+1].sim_s<=now) k++;
          if(Number(slider.value)!==k){slider.value=k;render(rows[k]);}
          if(k===rows.length-1) pause();
        };
        timer=setInterval(step,50);step();
      };
    }
  } catch {
    text('connection', '기록을 열 수 없음');
  }
}

byId('snow-before').addEventListener('click', () => { snowBefore = true; if (last) render(last); });
byId('snow-after').addEventListener('click', () => { snowBefore = false; if (last) render(last); });
byId('snow-pin').addEventListener('click', () => {
  pinned = !pinned;
  if (last) render(pinned ? last : latest || last);
  updateScrub();
});
byId('lane-show').addEventListener('click', () => { showLanes = !showLanes; if (last) render(last); });
byId('lane-heat').addEventListener('click', () => { if (last?.paint || last?.metadata?.scenario?.paint_lanes) showFlow = !showFlow; else showHeat = !showHeat; if (last) render(last); });
byId('lane-truth').addEventListener('click', () => { showTruth = !showTruth; if (last) render(last); });
window.addEventListener('resize', () => { if (last) render(last); });
render({mode: 'waiting'});
if (embeddedReplay) window.demoReplayReady = archive();
else if (replay) archive();
else live();
