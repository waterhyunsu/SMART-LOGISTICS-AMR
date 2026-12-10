// SMART-LOGISTICS 웹 관제 (E)
// 화면에 보이는 미션·Job·단계 상태는 모두 A가 준 값(a_state)이다. E는 요청과 발신 기록만 관리한다.

const $ = (s) => document.querySelector(s);
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
// A 상태 값은 A 코드(mission_manager/node.py) 그대로 소문자로 온다.
const KO = {
  pending: '대기', executing: '이동 중', waiting_confirmation: '인계 대기', completed: '완료',
  run_on: '허용됨', run_off: '실행 요청 전',
  idle: '대기', active: '운행 중', returning_home: 'HOME 복귀 중', recovery_required: 'A 복구 확인 중',
  applied: '계획 적용', deferred: '인계 후 재계획', rejected: '계획 거부', timeout: '계획 시간 초과', failed: '계획 실패',
  PENDING_SEND: '전송 중', UNCONFIRMED: '응답 미확인', RECOVERY_PENDING: 'A 복구 대기', ACCEPTED: '수락', REJECTED: '거부', CONFLICT: '충돌',
};
const badge = (s) => `<span class="st st-${esc(s)}">${esc(KO[s] || s)}</span>`;
const hms = (iso) => (iso ? new Date(iso).toLocaleTimeString('ko-KR', { hour12: false }) : '');

let S = { config: null, wps: {}, snap: null, live: false, lastA: null, lastAt: null };   // lastA: A가 마지막으로 응답한 상태

async function api(path, opts = {}) {
  const r = await fetch(path, { headers: { 'Content-Type': 'application/json' }, ...opts });
  const body = await r.json().catch(() => ({}));
  if (!r.ok) throw Object.assign(new Error(typeof body.detail === 'string' ? body.detail : r.statusText), { status: r.status });
  return body;
}
function msg(text, ok, keepFault) {
  const m = $('#form-msg'); m.className = `small ${ok ? 'ok' : 'err'}`; m.textContent = text;
  if (!keepFault) document.querySelectorAll('[data-fault]').forEach((x) => x.classList.remove('armed')); // 결함은 다음 요청 1회에만 적용
}

// ------------------------------------------------------------------ 실시간
function connect() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  ws.onopen = () => { $('#ws-badge').className = 'badge on'; $('#ws-badge').textContent = '웹 실시간'; };
  ws.onclose = () => {
    S.live = false;
    $('#ws-badge').className = 'badge off';
    $('#ws-badge').textContent = '웹 연결 끊김';
    render();
    setTimeout(connect, 2000);
  };
  ws.onmessage = (e) => {
    S.snap = JSON.parse(e.data);
    S.live = true;
    if (S.snap.a_connected) {
      S.lastA = S.snap.a_state;
      S.lastAt = new Date();
    }
    render();
  };
}

function render() {
  const s = S.snap; if (!s) return;
  const current = S.live && s.a_connected;
  const stale = !current && !!S.lastA;
  const a = current ? s.a_state : (S.lastA || {});
  $('#a-badge').className = `badge ${current ? 'on' : 'off'}`;
  const disconnectedLabel = S.live ? 'A 응답 없음' : 'A 연결 미확인';
  $('#a-badge').textContent = current ? `A 연결됨${a.source ? ` (${a.source})` : ''}` : disconnectedLabel;
  $('#where').textContent = `${location.host}${a.mission_id ? ` · 미션 ${String(a.mission_id).slice(0, 8)}` : ''}`;
  $('#grid').classList.toggle('stale', stale);
  const sb = $('#stale-banner');
  sb.hidden = current;
  if (!S.live) {
    sb.textContent = '웹 연결이 끊겼습니다. 다시 연결될 때까지 마지막 수신 상태를 표시합니다.';
  } else {
    sb.textContent = stale
      ? `A(Mission Manager)가 응답하지 않습니다. 아래는 ${S.lastAt.toLocaleTimeString('ko-KR', { hour12: false })}에 마지막으로 받은 상태입니다. 실제 진행과 다를 수 있습니다.`
      : 'A(Mission Manager)가 응답하지 않습니다. A 게이트웨이가 켜져 있는지 확인하세요.';
  }
  renderRecovery(a);
  const rb = $('#recovery-toggle'); if (rb) { rb.classList.toggle('armed', !!a.recovery_required); rb.textContent = a.recovery_required ? 'A 복구 완료 처리' : 'A 재시작(복구 대기)'; }
  renderMission(a, s.handoffs, stale);
  renderJobs(a);
  renderHandoffs(s.handoffs);
  renderJobRequests(s.job_requests);
  draw(a);
}

const allDone = (a) => (a.steps || []).length > 0 && a.steps.every((x) => x.status === 'completed');

// recovery_required: A가 진행 중이던 목표의 결과를 확정하지 못한 상태. 원인은 A 재시작만이 아니다
// (SIM에서는 Nav2가 HOME 목표를 중단(ABORTED)해서도 생겼다). 웹에서는 풀 수 없다.
function renderRecovery(a) {
  const el = $('#recovery-banner');
  el.hidden = !a.recovery_required;
  if (!a.recovery_required) return;
  const mock = S.config && S.config.run_mode === 'MOCK';
  el.innerHTML = [
    '<b>A 복구 확인 필요</b> — A가 진행 중이던 이동의 결과를 확정하지 못했습니다',
    mock ? ' (MOCK: A 재시작 흉내).' : ' (예: 로봇 이동 목표가 중단됨, A 재시작).',
    allDone(a) ? ' <b>적재·하역 확인은 모두 끝났고</b>, HOME 복귀만 확인되지 않았습니다.' : '',
    ' A가 D에게 기존 목표의 도착 여부를 확인하는 중이며, 확인되면 자동으로 풀립니다(그 뒤 실행을 다시 요청).',
    ' 오래 풀리지 않으면 로봇의 실제 위치를 확인하고 A 담당자에게 알려 주세요. 웹에서 직접 복구하지는 않습니다.',
    ' 이 동안 보낸 인계 요청은 "A 복구 대기"로 남고, 복구가 끝나면 같은 요청으로 자동 재전송됩니다.',
  ].join('');
}

// ------------------------------------------------------------------ 현재 미션 + 인계
// SIM 비용표 버전은 64자 해시 — 앞 20자만 보이고 전체는 마우스를 올리면 보인다
const shortRev = (r) => !r ? '-' : r.length > 24 ? `${r.slice(0, 20)}…` : r;

function renderMission(a, handoffs, stale) {
  // A가 실행을 허용하기 전(run_authorized=false)에는 '운행 중' 대신 '실행 요청 전'으로 표시
  $('#mission-status').innerHTML = a.recovery_required ? badge('recovery_required') : a.mission_status
    ? badge(a.mission_status === 'active' && !a.run_authorized ? 'run_off' : a.mission_status) : '';
  $('#mission-summary').innerHTML = a.mission_id ? `
    <dl class="kv">
      <dt>미션</dt><dd>${esc(a.mission_id)}</dd>
      <dt>활성 계획 버전</dt><dd>v${a.active_version ?? 0} ${a.plan_status ? badge(a.plan_status) : ''}</dd>
      <dt>비용표</dt><dd title="${esc(a.cost_revision || '')}">${esc(shortRev(a.cost_revision))}</dd>
      <dt>실행</dt><dd>${a.mission_status === 'completed' ? '<span class="muted">종료 (미션 완료)</span>'
        : a.recovery_required ? '<span class="muted">복구 확인 대기</span>'
        : a.run_authorized ? badge('run_on') : badge('run_off')}</dd>
      <dt>현재 목표</dt><dd>${esc(a.current_goal ? (a.current_goal.step_id || 'HOME 복귀') : '-')}</dd>
    </dl>` : '<span class="muted">미션 없음</span>';
  const canRun = S.live && S.snap.a_connected && (a.steps || []).length > 0 && !a.run_authorized
    && !a.recovery_required && a.mission_status !== 'completed';
  $('#run-btn').disabled = !canRun;
  $('#run-btn').textContent = a.run_authorized ? '미션 실행 중' : '미션 실행 요청';

  const box = $('#current-step');
  const goal = a.current_goal;
  const step = goal && goal.step_id ? (a.steps || []).find((x) => x.step_id === goal.step_id) : null;
  if (a.recovery_required) {
    const target = goal ? `<b>${esc(goal.waypoint_id)}</b> · ` : '';
    box.innerHTML = `<div class="box waiting"><p>${target}복구 확인 중</p></div>`;
  } else if (step && a.waiting_confirmation) {
    // 도착 → A가 인계 대기로 전환. 이 단계에 대한 E의 최근 발신 기록
    const last = (handoffs || []).find((h) => h.mission_id === a.mission_id && h.step_id === step.step_id);
    const open = last && ['PENDING_SEND', 'UNCONFIRMED', 'RECOVERY_PENDING'].includes(last.status);
    // 적재(수거) / 하역(전달) 확인 — 확인 전에는 A가 다음 목표를 보내지 않는다 (WEB_SIM.md 완료 기준 3)
    const action = step.kind === 'PICKUP' ? '적재 확인' : '하역 확인';
    const what = step.kind === 'PICKUP' ? '가방을 로봇에 실은 뒤' : '가방을 내린 뒤';
    box.innerHTML = `<div class="box waiting">
      <p><b>${esc(step.waypoint_id)}</b> 도착 · <b>${esc(step.step_id)}</b> ${badge('waiting_confirmation')}</p>
      ${(() => { const r = jobRoute(step.job_id); return r ? `<p class="small">주문 구간: <b>${esc(r.pickup)}</b> 수거 → <b>${esc(r.dropoff)}</b> 전달 (지금: ${step.kind === 'PICKUP' ? '수거 지점 적재' : '전달 지점 하역'})</p>` : ''; })()}
      <p class="small">${what} <b>${action}</b>을 눌러주세요. A가 수락해야 다음 목표로 출발합니다.</p>
      ${S.live && stale ? `<p class="small err">A 응답 없음: 눌러 두면 요청을 기록해 두었다가, A가 다시 응답할 때 같은 요청으로 자동 재전송합니다. A가 이미 다음 단계로 넘어갔다면 거부됩니다.</p>` : ''}
      ${open
        ? `<p class="small err">${last.status === 'RECOVERY_PENDING'
              ? `A가 복구 확인 중이라 요청 ${esc(last.event_id)} 을(를) 아직 처리하지 않았습니다. 복구가 끝나면 같은 요청으로 다시 보냅니다.`
              : `이전 요청 ${esc(last.event_id)} 의 결과를 모릅니다 (${esc(KO[last.status])}). 같은 요청으로 재전송하세요.`}</p>
           <button class="confirm" data-retry="${esc(last.event_id)}">재전송</button>`
        : `<button class="confirm" data-handoff="${esc(step.step_id)}">${action}</button>`}
      ${last && last.status === 'REJECTED' ? `<p class="small err">직전 요청이 거부됨 — 실제로 인계했다면 다시 누르세요 (새 요청)</p>` : ''}
    </div>`;
  } else if (step) {
    box.innerHTML = `<div class="box moving"><p><b>${esc(step.waypoint_id)}</b>(으)로 이동 중 · ${esc(step.step_id)} ${badge(step.status)}</p></div>`;
  } else if (goal) {
    box.innerHTML = `<div class="box moving"><p><b>HOME</b>(으)로 복귀 중 <span class="small muted">(물품 인계 단계 아님)</span></p></div>`;
  } else if ((a.steps || []).length && !a.run_authorized && a.mission_status !== 'completed') {
    box.innerHTML = `<div class="box"><p>작업이 등록되었습니다. <b>미션 실행 요청</b>을 누르면 A가 준비 상태를 확인한 뒤 출발합니다.</p></div>`;
  } else if (a.mission_status === 'completed') {
    box.innerHTML = `<div class="box"><p>모든 인계와 HOME 복귀가 끝났습니다</p></div>`;
  } else box.innerHTML = '';

  box.querySelectorAll('[data-handoff]').forEach((b) => b.onclick = async () => {
    b.disabled = true;
    try { const r = await api('/api/handoffs', { method: 'POST', body: JSON.stringify({ mission_id: a.mission_id, step_id: b.dataset.handoff }) });
          msg(`${r.event_id}: ${KO[r.status]}`, r.status === 'ACCEPTED'); }
    catch (e) { msg(e.message); b.disabled = false; }
  });
  box.querySelectorAll('[data-retry]').forEach((b) => b.onclick = () => retryHandoff(b.dataset.retry, b));

  // 남은 계획 (A가 승인한 순서)
  const plan = [goal && goal.step_id, ...(a.order || [])].filter(Boolean);
  const deferred = a.deferred_order || null;
  $('#plan-view').innerHTML = plan.length || deferred ? `
    <div><b>방문 계획 v${a.active_version}</b> <span class="muted small">A가 승인한 순서</span></div>
    <div class="route">${plan.map((id, i) => `<span class="wp ${i === 0 && goal && goal.step_id ? 'now' : ''}">${esc(id)}</span>`).join('<span class="muted">→</span>')}</div>
    ${deferred ? `<div class="small muted" style="margin-top:6px">재계획 보류 (현재 단계 인계 후 적용): ${deferred.map(esc).join(', ')}</div>` : ''}` : '';
}

async function retryHandoff(id, btn) {
  if (btn) btn.disabled = true;
  try { const r = await api(`/api/handoffs/${encodeURIComponent(id)}/retry`, { method: 'POST' });
        msg(`${r.event_id} 재전송: ${KO[r.status]}`, r.status === 'ACCEPTED'); }
  catch (e) { msg(e.message); }
  if (btn) btn.disabled = false;
}

// ------------------------------------------------------------------ Job 목록 (A 상태)
function renderJobs(a) {
  const steps = {}; (a.steps || []).forEach((x) => { (steps[x.job_id] ||= {})[x.kind] = x; });
  $('#job-table tbody').innerHTML = (a.jobs || []).map((j) => {
    const p = steps[j.job_id]?.PICKUP, d = steps[j.job_id]?.DROPOFF;
    return `<tr><td><b>${esc(j.job_id)}</b></td><td>${esc(p?.waypoint_id)} → ${esc(d?.waypoint_id)}</td>
      <td>${p ? badge(p.status) : ''}</td><td>${d ? badge(d.status) : ''}</td><td>${badge(j.status)}</td></tr>`;
  }).join('') || '<tr><td colspan="5" class="muted">A에 등록된 Job이 없습니다</td></tr>';
}

// ------------------------------------------------------------------ E 발신 기록
// step_id(JOB-xxx-PICKUP/DROPOFF) → 주문의 수거·전달 지점. E 작업 요청 기록(미션이 바뀌어도 남음)을 먼저 보고, 없으면 A 단계에서 찾는다.
function jobRoute(jobId) {
  const r = (S.snap?.job_requests || []).find((x) => x.job_id === jobId);
  if (r) return { pickup: r.pickup, dropoff: r.dropoff };
  const st = (S.snap?.a_state?.steps || []).filter((x) => x.job_id === jobId);
  const p = st.find((x) => x.kind === 'PICKUP'), d = st.find((x) => x.kind === 'DROPOFF');
  return p || d ? { pickup: p?.waypoint_id, dropoff: d?.waypoint_id } : null;
}
function handoffWhere(stepId) {
  const m = /^(.*)-(PICKUP|DROPOFF)$/.exec(stepId || '');
  if (!m) return { kind: '-', at: '', route: null, job: '' };
  const route = jobRoute(m[1]), pickup = m[2] === 'PICKUP';
  return { kind: pickup ? '적재' : '하역', at: route ? (pickup ? route.pickup : route.dropoff) : '', route, job: m[1] };
}

function renderHandoffs(rows) {
  const curMission = S.snap?.a_state?.mission_id;
  $('#handoff-table tbody').innerHTML = (rows || []).slice(0, 12).map((h) => {
    const w = handoffWhere(h.step_id);
    const other = curMission && h.mission_id && h.mission_id !== curMission;
    return `<tr${other ? ' class="other-mission" title="이전 미션의 기록"' : ''}>
    <td class="mono">${esc(h.event_id)}</td>
    <td><b>${esc(w.kind)}</b>${w.at ? ` @ <b>${esc(w.at)}</b>` : ''}<div class="small muted mono">${esc(h.step_id)}</div></td>
    <td>${w.route ? `${esc(w.route.pickup)} → ${esc(w.route.dropoff)}` : '-'}<div class="small muted">${esc(w.job)}${other ? ' · 이전 미션' : ''}</div></td>
    <td>${badge(h.status)}${h.last_error ? `<div class="small muted">${esc(h.last_error)}</div>` : ''}</td>
    <td>${h.attempts}</td><td class="small">${hms(h.updated_at)}</td>
    <td>${['PENDING_SEND', 'UNCONFIRMED', 'RECOVERY_PENDING'].includes(h.status) ? `<button class="retry small" data-hretry="${esc(h.event_id)}">재전송</button>` : ''}</td></tr>`;
  }).join('') || '<tr><td colspan="7" class="muted">기록 없음</td></tr>';
  document.querySelectorAll('[data-hretry]').forEach((b) => b.onclick = () => retryHandoff(b.dataset.hretry, b));
}

function renderJobRequests(rows) {
  $('#jobreq-table tbody').innerHTML = (rows || []).slice(0, 12).map((r) => `<tr>
    <td class="mono">${esc(r.request_id)}</td><td>${esc(r.pickup)} → ${esc(r.dropoff)}</td>
    <td>${badge(r.status)}${r.last_error || r.reason ? `<div class="small muted">${esc(r.last_error || r.reason)}</div>` : ''}</td>
    <td>${esc(r.job_id || '-')}</td><td>${r.attempts}</td>
    <td>${['PENDING_SEND', 'UNCONFIRMED'].includes(r.status) ? `<button class="retry small" data-jretry="${esc(r.request_id)}">재전송</button>` : ''}</td></tr>`).join('')
    || '<tr><td colspan="6" class="muted">기록 없음</td></tr>';
  document.querySelectorAll('[data-jretry]').forEach((b) => b.onclick = async () => {
    b.disabled = true;
    try { const r = await api(`/api/job-requests/${encodeURIComponent(b.dataset.jretry)}/retry`, { method: 'POST' }); msg(`${r.request_id} 재전송: ${KO[r.status]}`, r.status === 'ACCEPTED'); }
    catch (e) { msg(e.message); b.disabled = false; }
  });
}

// ------------------------------------------------------------------ 지도
const canvas = $('#map'), ctx = canvas.getContext('2d');
// ------------------------------------------------------------------ 배경 지도 (Nav2 점유 격자, 표시 전용)
// 서버가 지도 yaml·pgm 원본을 그대로 준다 → 여기서 PGM(P5)을 읽어 색만 입힌다. 좌표 계산은 하지 않는다.
async function loadMap(meta) {
  const buf = new Uint8Array(await (await fetch(meta.image_url)).arrayBuffer());
  let i = 0; const tok = [];
  while (tok.length < 4) {                                       // 헤더: P5 W H maxval (주석 # 무시)
    while (/\s/.test(String.fromCharCode(buf[i]))) i++;
    if (buf[i] === 35) { while (buf[i] !== 10) i++; continue; }
    let t = ''; while (!/\s/.test(String.fromCharCode(buf[i]))) t += String.fromCharCode(buf[i++]);
    tok.push(t);
  }
  i++;                                                            // maxval 뒤 공백 1바이트
  if (tok[0] !== 'P5') throw new Error('PGM(P5) 지도만 지원');
  const W = +tok[1], H = +tok[2], max = +tok[3];
  const off = document.createElement('canvas'); off.width = W; off.height = H;
  const c2 = off.getContext('2d'), img = c2.createImageData(W, H);
  for (let k = 0; k < W * H; k++) {
    const v = buf[i + k] / max, occ = meta.negate ? v : 1 - v;  // Nav2 map_server 규칙: 점유 확률
    const rgb = occ > meta.occupied_thresh ? [203, 209, 214] : (occ < meta.free_thresh ? [250, 251, 252] : [228, 231, 235]);
    img.data.set([...rgb, 255], k * 4);
  }
  c2.putImageData(img, 0, 0);
  S.map = { ...meta, W, H, canvas: off, grid: buildGrid(buf.subarray(i, i + W * H), W, H, max, meta) };
  S.paths = new Map();
  canvas.height = Math.round(canvas.width * H / W);   // 캔버스 비율을 지도에 맞춤 (넓은 공항 지도가 작게 보이지 않게)
  if (S.snap) render();
}

// ------------------------------------------------------------------ 표시용 경로 (지도 빈 공간을 따라)
// A 게이트웨이는 Nav2 실제 경로를 주지 않는다. 그래서 지점 사이를 직선으로 이으면 벽·지도 밖을 지나간다.
// 여기서는 같은 지도로 격자 A*를 돌려 "벽을 피하는 예상 경로"를 그린다. 표시 전용이며 Nav2 실제 경로와는 다를 수 있다.
const GRID_RES = 0.1;          // m/칸 (지도 0.05 m를 2배로 묶음)
const CLEAR_M = 0.35;          // 벽에서 띄울 거리 (로봇 반경 0.22 m + 여유)
function buildGrid(px, W, H, max, meta) {
  const k = Math.max(1, Math.round(GRID_RES / meta.resolution)), gw = Math.ceil(W / k), gh = Math.ceil(H / k);
  const blocked = new Uint8Array(gw * gh);
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    const v = px[y * W + x] / max, occ = meta.negate ? v : 1 - v;
    if (occ >= meta.free_thresh) blocked[Math.floor((H - 1 - y) / k) * gw + Math.floor(x / k)] = 1;   // 벽·미확인(지도 밖) = 못 지나감. 행은 아래→위
  }
  const r = Math.ceil(CLEAR_M / (meta.resolution * k)), inflated = new Uint8Array(blocked);
  for (let y = 0; y < gh; y++) for (let x = 0; x < gw; x++) if (blocked[y * gw + x])
    for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
      if (dx * dx + dy * dy > r * r) continue;
      const X = x + dx, Y = y + dy; if (X >= 0 && Y >= 0 && X < gw && Y < gh) inflated[Y * gw + X] = 1;
    }
  return { gw, gh, cell: meta.resolution * k, ox: meta.origin[0], oy: meta.origin[1], blocked: inflated };
}
function nearestFree(g, c) {   // 지점이 벽 여유 안에 있으면 가장 가까운 빈 칸에서 시작
  if (!g.blocked[c]) return c;
  const cx = c % g.gw, cy = (c / g.gw) | 0;
  for (let r = 1; r < 15; r++) for (let dy = -r; dy <= r; dy++) for (let dx = -r; dx <= r; dx++) {
    const X = cx + dx, Y = cy + dy;
    if (X >= 0 && Y >= 0 && X < g.gw && Y < g.gh && !g.blocked[Y * g.gw + X]) return Y * g.gw + X;
  }
  return c;
}
function gridPath(g, a, b) {    // 8방향 A* → 시야가 트인 점끼리 이어 매끈하게
  const toC = ([x, y]) => {
    const X = Math.min(g.gw - 1, Math.max(0, Math.floor((x - g.ox) / g.cell))), Y = Math.min(g.gh - 1, Math.max(0, Math.floor((y - g.oy) / g.cell)));
    return Y * g.gw + X;
  };
  const s = nearestFree(g, toC(a)), t = nearestFree(g, toC(b)), n = g.gw * g.gh;
  const cost = new Float32Array(n).fill(Infinity), from = new Int32Array(n).fill(-1), done = new Uint8Array(n);
  const tx = t % g.gw, ty = (t / g.gw) | 0;
  const h = (c) => { const dx = Math.abs(c % g.gw - tx), dy = Math.abs(((c / g.gw) | 0) - ty); return dx + dy + (Math.SQRT2 - 2) * Math.min(dx, dy); };
  const heap = [[h(s), s]]; cost[s] = 0;
  const push = (it) => { heap.push(it); let i = heap.length - 1; while (i > 0) { const p = (i - 1) >> 1; if (heap[p][0] <= heap[i][0]) break; [heap[p], heap[i]] = [heap[i], heap[p]]; i = p; } };
  const pop = () => { const top = heap[0], last = heap.pop(); if (heap.length) { heap[0] = last; let i = 0; for (;;) { const l = 2 * i + 1, r = l + 1; let m = i; if (l < heap.length && heap[l][0] < heap[m][0]) m = l; if (r < heap.length && heap[r][0] < heap[m][0]) m = r; if (m === i) break; [heap[m], heap[i]] = [heap[i], heap[m]]; i = m; } } return top; };
  while (heap.length) {
    const [, c] = pop(); if (done[c]) continue; done[c] = 1; if (c === t) break;
    const cx = c % g.gw, cy = (c / g.gw) | 0;
    for (let dy = -1; dy <= 1; dy++) for (let dx = -1; dx <= 1; dx++) {
      if (!dx && !dy) continue;
      const X = cx + dx, Y = cy + dy; if (X < 0 || Y < 0 || X >= g.gw || Y >= g.gh) continue;
      const nc = Y * g.gw + X; if (g.blocked[nc] || done[nc]) continue;
      if (dx && dy && (g.blocked[cy * g.gw + X] || g.blocked[Y * g.gw + cx])) continue;   // 모서리 끼어 지나가기 금지
      const nd = cost[c] + (dx && dy ? Math.SQRT2 : 1);
      if (nd < cost[nc]) { cost[nc] = nd; from[nc] = c; push([nd + h(nc), nc]); }
    }
  }
  if (t !== s && from[t] < 0) return null;   // 길 없음 (구역이 막힌 경우)
  const cells = []; for (let c = t; c >= 0; c = c === s ? -1 : from[c]) cells.push(c);
  cells.reverse();
  const clear = (c1, c2) => {   // 두 칸 사이 직선이 빈 칸만 지나는지
    let x0 = c1 % g.gw, y0 = (c1 / g.gw) | 0; const x1 = c2 % g.gw, y1 = (c2 / g.gw) | 0;
    const dx = Math.abs(x1 - x0), dy = -Math.abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1; let e = dx + dy;
    for (;;) { if (g.blocked[y0 * g.gw + x0]) return false; if (x0 === x1 && y0 === y1) return true; const e2 = 2 * e; if (e2 >= dy) { e += dy; x0 += sx; } if (e2 <= dx) { e += dx; y0 += sy; } }
  };
  const keep = [cells[0]];
  for (let i = 1; i < cells.length; i++) if (!clear(keep[keep.length - 1], cells[i])) keep.push(cells[i - 1]);
  keep.push(cells[cells.length - 1]);
  const pts = keep.map((c) => [g.ox + (c % g.gw + 0.5) * g.cell, g.oy + (((c / g.gw) | 0) + 0.5) * g.cell]);
  pts[0] = a; pts[pts.length - 1] = b;   // 양 끝은 실제 지점 좌표
  return pts;
}
function routeSegment(a, b) {
  if (!S.map?.grid) return [a, b];
  const key = `${a[0].toFixed(1)},${a[1].toFixed(1)}>${b[0].toFixed(1)},${b[1].toFixed(1)}`;
  if (!S.paths.has(key)) { if (S.paths.size > 200) S.paths.clear(); S.paths.set(key, gridPath(S.map.grid, a, b)); }
  return S.paths.get(key);   // null이면 길 없음
}

function view() {
  if (S.map) {   // 지도 전체가 보이게
    const m = S.map, x0 = m.origin[0], y0 = m.origin[1], x1 = x0 + m.W * m.resolution, y1 = y0 + m.H * m.resolution;
    const b = { minX: x0 - 0.3, maxX: x1 + 0.3, minY: y0 - 0.3, maxY: y1 + 0.3 };
    const w = b.maxX - b.minX, h = b.maxY - b.minY, s = Math.min(canvas.width / w, canvas.height / h);
    return { b, s, ox: (canvas.width - w * s) / 2, oy: (canvas.height - h * s) / 2 };
  }
  const pts = Object.values(S.wps).map((w) => [w.x, w.y]);
  const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
  // 여백은 지도 크기에 비례 (공항 SIM ~30 m에서도 가장자리 지점 라벨이 잘리지 않게)
  const pad = Math.max(0.6, 0.08 * Math.max(Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys)));
  const b = { minX: Math.min(...xs) - pad, maxX: Math.max(...xs) + pad, minY: Math.min(...ys) - pad, maxY: Math.max(...ys) + pad };
  const w = b.maxX - b.minX, h = b.maxY - b.minY, s = Math.min(canvas.width / w, canvas.height / h);
  return { b, s, ox: (canvas.width - w * s) / 2, oy: (canvas.height - h * s) / 2 };
}
const px = (x, y, v) => [v.ox + (x - v.b.minX) * v.s, canvas.height - (v.oy + (y - v.b.minY) * v.s)];

function draw(a) {
  if (!S.config) return;
  const v = view();
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (S.map) {   // 배경 지도: 이미지 왼쪽 위 = map (origin.x, origin.y + 높이)
    const m = S.map, [X, Y] = px(m.origin[0], m.origin[1] + m.H * m.resolution, v);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(m.canvas, X, Y, m.W * m.resolution * v.s, m.H * m.resolution * v.s);
  }
  ctx.strokeStyle = '#eceef1'; ctx.lineWidth = 1;
  const g = S.map ? 5 : (v.b.maxX - v.b.minX > 15 ? 5 : 1);   // 격자 간격 (m). 지도가 있으면 5 m 옅게
  ctx.strokeStyle = S.map ? 'rgba(148,163,184,0.18)' : '#eceef1';
  for (let x = Math.ceil(v.b.minX / g) * g; x <= v.b.maxX; x += g) { const [x1, y1] = px(x, v.b.minY, v), [, y2] = px(x, v.b.maxY, v); ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x1, y2); ctx.stroke(); }
  for (let y = Math.ceil(v.b.minY / g) * g; y <= v.b.maxY; y += g) { const [x1, y1] = px(v.b.minX, y, v), [x2] = px(v.b.maxX, y, v); ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y1); ctx.stroke(); }

  const stepWp = Object.fromEntries((a.steps || []).map((x) => [x.step_id, x.waypoint_id]));
  const target = a.current_goal ? a.current_goal.waypoint_id : null;
  // 남은 계획 경로
  const route = [];
  if (a.robot) route.push([a.robot.x, a.robot.y]);
  [a.current_goal && a.current_goal.step_id, ...(a.order || [])].filter(Boolean).forEach((id) => { const w = S.wps[stepWp[id]]; if (w) route.push([w.x, w.y]); });
  if (['active', 'returning_home'].includes(a.mission_status) && S.wps.HOME) route.push([S.wps.HOME.x, S.wps.HOME.y]);
  if (route.length > 1) {
    ctx.lineWidth = 3; ctx.setLineDash([10, 7]);
    for (let i = 1; i < route.length; i++) {
      const seg = routeSegment(route[i - 1], route[i]);
      ctx.strokeStyle = seg ? '#d97706' : 'rgba(220,38,38,0.6)';   // 길을 못 찾으면 빨간 직선 (지도상 막힘)
      ctx.beginPath();
      (seg || [route[i - 1], route[i]]).forEach(([x, y], k) => { const [X, Y] = px(x, y, v); k ? ctx.lineTo(X, Y) : ctx.moveTo(X, Y); });
      ctx.stroke();
    }
    ctx.setLineDash([]);
  }
  for (const w of Object.values(S.wps)) {
    const [X, Y] = px(w.x, w.y, v);
    const r = S.map ? 12 : 17;   // 지도 위에서는 지점 표시를 작게
    ctx.beginPath(); ctx.arc(X, Y, r, 0, Math.PI * 2);
    ctx.fillStyle = w.id === target ? '#f97316' : (w.id === 'HOME' ? '#4f46e5' : '#374151'); ctx.fill();
    ctx.fillStyle = '#fff'; ctx.font = `bold ${S.map ? 11 : 13}px sans-serif`; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(w.id === 'HOME' ? 'H' : w.id.replace('PICKUP_', 'P').replace('DROP_', 'D').slice(0, 3), X, Y);
    if (!S.map) { ctx.fillStyle = '#374151'; ctx.font = '12px sans-serif'; ctx.fillText(w.id, X, Y + 28); }   // 지도 위에서는 원 안 글자로 충분
  }
  if (a.robot) {
    const [X, Y] = px(a.robot.x, a.robot.y, v);
    ctx.beginPath(); ctx.arc(X, Y, 9, 0, Math.PI * 2); ctx.fillStyle = '#2563eb'; ctx.fill();
    ctx.strokeStyle = '#fff'; ctx.lineWidth = 3; ctx.stroke();
    $('#robot-text').textContent = `${a.source === 'MOCK' ? 'MOCK 위치' : '위치'} x ${a.robot.x.toFixed(2)} y ${a.robot.y.toFixed(2)}`;
  }
}

// ------------------------------------------------------------------ 요청
function setupJobForm(form) {
  const { pickup, dropoff } = form.elements;
  const submit = form.querySelector('[type=submit]');
  const newOrder = $('#new-job');
  const storageKey = 'moveit.pendingOrder.' + S.config.run_mode;
  let intent;
  try {
    intent = JSON.parse(sessionStorage.getItem(storageKey) || 'null');
  } catch {
    msg('주문 기록을 읽을 수 없습니다. 브라우저의 사이트 저장 권한을 확인해 주세요.', false);
    return;
  }
  let sending = false;
  let received = false;

  function refresh() {
    pickup.disabled = dropoff.disabled = !!intent && !received;
    submit.disabled = sending || received;
    submit.textContent = received ? '요청 기록됨' : intent ? '같은 요청 확인' : '작업 요청';
    newOrder.hidden = !received;
  }
  function reset() {
    intent = null;
    received = false;
    refresh();
  }
  if (intent) {
    pickup.value = intent.pickup;
    dropoff.value = intent.dropoff;
  }
  newOrder.onclick = reset;
  form.onchange = () => { if (received) reset(); };
  form.onsubmit = async (e) => {
    e.preventDefault();
    if (sending || received) return;
    sending = true;
    try {
      if (!intent) {
        // getRandomValues also works on the robot's plain HTTP LAN address.
        const id = Array.from(crypto.getRandomValues(new Uint8Array(16)),
          value => value.toString(16).padStart(2, '0')).join('');
        intent = { intent_id: id, pickup: pickup.value, dropoff: dropoff.value };
      }
      sessionStorage.setItem(storageKey, JSON.stringify(intent));
      refresh();
      const r = await api('/api/job-requests', { method: 'POST', body: JSON.stringify(intent) });
      if (r?.request_id !== `req-${intent.intent_id}` || !r.job_id || !KO[r.status]) {
        throw new Error('접수 기록을 확인할 수 없습니다. 같은 요청 확인을 눌러 주세요.');
      }
      received = true;
      sessionStorage.removeItem(storageKey);
      msg(`${r.request_id}: ${KO[r.status]} → ${r.job_id}`, r.status === 'ACCEPTED');
    } catch (err) {
      if (err.status === 422 || err.status === 409) {
        sessionStorage.removeItem(storageKey);
        reset();
      }
      msg(err.message, false);
    } finally {
      sending = false;
      refresh();
    }
  };
  refresh();
}
document.querySelectorAll('[data-fault]').forEach((b) => b.onclick = async () => {
  const body = { drop_next_ack: false, timeout_next: false, not_ready: !(S.snap?.a_state?.ready ?? true) }; body[b.dataset.fault] = true;
  await api('/api/mock/faults', { method: 'POST', body: JSON.stringify(body) });
  document.querySelectorAll('[data-fault]').forEach((x) => x.classList.toggle('armed', x === b));
  msg(`다음 요청 1회에 '${b.textContent}' 적용됨`, true, true);
});

$('#run-btn').onclick = async () => {
  const a = S.snap && S.snap.a_state; if (!a || !a.mission_id) return;
  try { const r = await api('/api/mission/run', { method: 'POST', body: JSON.stringify({ mission_id: a.mission_id }) });
        msg(r.outcome === 'accepted' ? `미션 실행 허용됨${r.reason ? ` (${r.reason})` : ''}` : `미션 실행 거부: ${r.reason}`, r.outcome === 'accepted'); }
  catch (e) { msg(e.message); }
};

$('#recovery-toggle').onclick = async () => {
  const on = !(S.snap && S.snap.a_state && S.snap.a_state.recovery_required);
  await api('/api/mock/recovery', { method: 'POST', body: JSON.stringify({ required: on }) });
  msg(on ? 'MOCK: A가 복구 확인 중 상태 — 새 인계는 처리되지 않음' : 'MOCK: A 복구 완료 — 대기 중인 요청을 재전송하세요', true, true);
};

(async () => {
  while (!S.config) {
    try {
      const config = await api('/api/config', { signal: AbortSignal.timeout(5000) });
      if (!Array.isArray(config.waypoints) || !Array.isArray(config.pickups) || !Array.isArray(config.dropoffs)) {
        throw new Error('지점 설정을 읽을 수 없습니다');
      }
      S.config = config;
    } catch {
      $('#ws-badge').textContent = '웹 설정 다시 연결 중';
      await new Promise(resolve => setTimeout(resolve, 2000));
    }
  }
  S.config.waypoints.forEach((w) => { S.wps[w.id] = w; });
  $('#mode-badge').textContent = S.config.run_mode; $('#mode-badge').className = 'badge mode';
  $('#mock-tools').hidden = S.config.run_mode !== 'MOCK';
  $('#map-src').textContent = `지점: ${S.config.waypoint_source || '-'}${S.config.map ? ` · 지도: ${S.config.map.source}` : ''} (화면 표시용, 좌표는 E가 정하지 않음)${S.config.map ? ' · 주황 점선: 지도 빈 공간을 따라 그린 예상 경로 (Nav2 실제 경로와 다를 수 있음)' : ''}`;
  if (S.config.map) loadMap(S.config.map).catch((e) => { $('#map-src').textContent += ` · 지도 표시 실패: ${e.message}`; });
  // 수거·전달 후보는 서버 설정을 따른다 (공항 SIM: 수거 S*, 전달 G*)
  const opts = (ids) => ids.map((id) => `<option title="${esc(S.wps[id]?.role)}">${esc(id)}</option>`).join('');
  const pick = $('#job-form [name=pickup]'), drop = $('#job-form [name=dropoff]');
  pick.innerHTML = opts(S.config.pickups); drop.innerHTML = opts(S.config.dropoffs);
  if (S.config.pickups.includes('S4') && S.config.dropoffs.includes('G8')) { pick.value = 'S4'; drop.value = 'G8'; }  // 첫 연동 주문
  else { pick.value = S.config.pickups.find((id) => id !== 'HOME') || S.config.pickups[0]; drop.selectedIndex = S.config.dropoffs.length - 1; }
  setupJobForm($('#job-form'));
  $('#plan-src').textContent = S.config.cost_revision
    ? `시작 지점 ${S.config.start_waypoint} · 비용표 ${S.config.cost_revision} (MOCK 설정값)`
    : '시작 지점·비용표 버전은 A가 정합니다 (현재 값은 미션 정보에 표시)';
  connect();
})();
