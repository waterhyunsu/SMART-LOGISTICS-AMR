// 무적재 이동 화면 (/navigate). 기준: docs/REAL_NAVIGATION_API.md v1 [초안-팀합의필요]
// 브라우저는 E(/api/nav/*)에만 연결한다. E는 A(지금은 로컬 MOCK)의 응답을 그대로 전달한다.
// 화면에는 A가 확인한 값만 표시한다. 위치·승인·속도·목표 UUID·도착 결과를 입력받지 않는다.
const N = window.NavLogic;
const $ = (id) => document.getElementById(id);
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const KEY = 'moveit.navigate.v1';
const EMBED = new URLSearchParams(location.search).has('embed');   // 인계 화면 안 (머리줄·물류 칸·인계 화면 버튼 없음)
const P = { cfg: null, conn: false, ctx: null, ctxSent: 0, mine: null, watch: null, pick: null, sending: false, canceling: false,
  log: [], replay: false, test: new URLSearchParams(location.search).has('test') };

const REASON = {
  not_ready: '로봇의 출발 준비가 아직이에요. 관제 담당자에게 확인해 주세요.',
  owner_busy: '로봇이 다른 작업(물류 운행 또는 다른 이동) 중이라 받을 수 없어요.',
  unknown_stop_or_map: '목적지 정보가 바뀌었어요. 목적지를 다시 골라 주세요.',
  command_id_conflict: '요청을 처리하지 못했어요. 관제 담당자에게 알려 주세요.',
  retired_command: '이 요청은 접수되지 않은 채 종료됐어요. 로봇은 출발하지 않습니다.',
  invalid_id: '요청을 처리하지 못했어요. 관제 담당자에게 알려 주세요.',
  invalid_request: '요청을 처리하지 못했어요. 관제 담당자에게 알려 주세요.',
  cargo_on_board: '적재함에 짐이 있어 이동할 수 없어요. 하역을 마치고 칸을 비워 주세요.',
  cargo_unknown: '적재함 상태를 알 수 없어 이동할 수 없어요. 관제 담당자에게 알려 주세요.',
};
const toWp = (w) => { const c = String(w).slice(-1); return /[0-9]/.test(c) ? `${w}${'036'.includes(c) ? '으로' : '로'}` : w === 'HOME' ? 'HOME으로' : `${w}로`; };
const josa = (w) => toWp(w).slice(String(w).length);
const short = (u) => (u ? `${String(u).slice(0, 8)}…` : '-');
const newId = () => Array.from(crypto.getRandomValues(new Uint8Array(16)), (v) => v.toString(16).padStart(2, '0')).join('');

function note(t) { if (!t) return; P.log.unshift({ t: new Date().toLocaleTimeString('ko-KR', { hour12: false }), text: t }); P.log = P.log.slice(0, 80); }
function save() { try { localStorage.setItem(KEY, JSON.stringify({ mine: P.mine, store: P.store })); } catch { /* 저장 불가여도 동작 */ } }
function load() {
  try {
    const saved = JSON.parse(localStorage.getItem(KEY) || '{}');
    P.mine = saved.mine ?? null;
    P.store = saved.store;
  } catch { /* 무시 */ }
}

async function call(method, path, body) {
  try {
    const r = await fetch(path, { method, headers: { 'Content-Type': 'application/json' }, cache: 'no-store',
      body: body === undefined ? undefined : JSON.stringify(body), signal: AbortSignal.timeout(4500) });
    let b = {}; try { b = await r.json(); } catch { b = {}; }
    if (!P.conn) note('연결됨 — 기존 요청 번호부터 조회');
    P.conn = true; return { http: r.status, body: b };
  } catch {
    if (P.conn) note('연결 끊김 / 응답 없음');
    P.conn = false; return { http: 0, body: { error: 'unconfirmed', reason: 'no_response' } };
  }
}

// 명령 응답 반영 (mine 또는 watch). http 0(연결 실패)은 503 결과 미확인과 같게
function take(slot, kind, res, id) {
  let c = P[slot];
  if (slot === 'watch' && c && !c.waypoint && res.http === 200 && res.body.command_id === c.id)
    c = { ...c, waypoint: res.body.waypoint_id, map: res.body.map_revision };   // 다른 단말이 만든 활성 명령: 첫 영수증으로 내용을 안다
  const r = N.apply(c, kind, res.http || 503, res.body, id);
  P[slot] = r.cmd; note(r.note);
  save();
}

// 도착 영수증은 과거 기록이다. 현재 지점 표시는 같은 지도에서 확인된 현재 좌표만 사용한다.
const ARR_TOL_M = 0.3;

// 새 요청을 막는 명령: 끝나지 않은 내 명령, 없으면 E 가 결과를 아직 확인 못 한 다른 화면·직접 API 명령
const gate = () => (!N.isDone(P.mine) || !P.watch || N.isDone(P.watch) ? P.mine : P.watch);

// ------------------------------------------------------------ 조작 (사람이 누를 때만)
async function request(waypoint) {   // 새 요청만. 결과 모름·404 에서 브라우저가 재송신하지 않는다 (A1_MOCK.md A-5)
  if (P.replay) return;
  const [ok] = N.canRequest(P.ctx?.body, gate(), { conn: P.conn, sending: P.sending, modeOk: P.ctx?.modeOk });
  if (!ok) return;
  const c = N.newCommand(P.mine, waypoint, P.ctx.body.map_revision, newId());
  if (!c) return;
  P.mine = c; P.watch = null; note(`${c.id.slice(0, 8)} ${waypoint} 이동 요청`);
  P.sending = true; save(); render();                       // 누른 즉시 잠금 (보내기 전에 ID 저장)
  const m = P.mine;
  const res = await call('POST', '/api/nav/commands', { command_id: m.id, waypoint_id: m.waypoint, map_revision: m.map });
  take('mine', 'submit', res, m.id);
  P.sending = false; render();
  if (res.http >= 400 && res.http < 500) setTimeout(tick, 0);   // A가 거절하면(예: 다른 단말이 먼저 점유) 다음 폴링을 기다리지 않고 바로 상태 확인. 미확인(5xx)은 기존대로 '결과 미확인' 표시 뒤 같은 ID 조회
}

async function cancel() {
  const c = shown();
  if (!c || P.canceling || !N.canCancel(P.ctx?.body, c, { conn: P.conn, canceling: P.canceling, modeOk: P.ctx?.modeOk })) return;
  const slot = c === P.mine ? 'mine' : 'watch';
  P.canceling = true; note(`${c.id.slice(0, 8)} 취소 요청`); render();
  const res = await call('POST', `/api/nav/commands/${encodeURIComponent(c.id)}/cancel`);
  take(slot, 'cancel', res, c.id);
  if (res.http !== 200) take(slot, 'get', await call('GET', `/api/nav/commands/${encodeURIComponent(c.id)}`), c.id);
  P.canceling = false; render();
  if (res.http >= 400 && res.http < 500) setTimeout(tick, 0);
}

// ------------------------------------------------------------ 조회 (1초마다)
const needs = (c) => c && !c.error && !(c.r && N.TERMINAL.has(c.r.state) && c.comm === 'ok' && !c.lock);
let busy = false;
async function tick() {
  if (busy || P.replay) { if (P.test) testState(); return; }
  busy = true;
  try {
    const seq = ++P.ctxSent;
    const res = await call('GET', '/api/nav/context');
    if (res.http === 200) {
      const r = N.applyContext(P.ctx, seq, res.body, P.cfg.nav_mode);
      if (r.mapChanged) { P.pick = null; note(`지도 버전 바뀜 → 선택 지움 (${res.body.map_revision})`); }
      P.ctx = r.ctx; P.aDown = false;
    } else {
      // 다른 조회가 성공해도 최신 context를 받기 전에는 조작을 잠근다.
      P.ctx = P.ctx && { ...P.ctx, body: null };
      P.aDown = !res.http || res.http >= 500;
      render();
    }
    const sres = await call('GET', '/api/nav/summary');   // 결과 미확인 명령 + 적재함 상태 (E 요약)
    P.esum = sres.http === 200 ? sres.body : null;
    if (needs(P.mine) && !P.sending) take('mine', 'get', await call('GET', `/api/nav/commands/${encodeURIComponent(P.mine.id)}`), P.mine.id);
    const act = P.ctx?.body?.active_command_id;
    if (act && act !== P.mine?.id) {                       // 다른 단말·다른 조작의 활성 명령: 따로 조회 (내 명령에 덮어쓰지 않음)
      if (P.watch?.id !== act) P.watch = { id: act, waypoint: null, map: null, r: null, error: null, comm: 'ok', lock: null, observed: true };
      take('watch', 'get', await call('GET', `/api/nav/commands/${encodeURIComponent(act)}`), act);
    } else if (P.watch && needs(P.watch)) {
      take('watch', 'get', await call('GET', `/api/nav/commands/${encodeURIComponent(P.watch.id)}`), P.watch.id);
    } else if (!act && N.isDone(P.mine) && !P.sending) {
      // A 활성 명령은 없지만 E 가 보낸 명령 중 결과를 모르는 것(응답 유실·404)이 있으면 그 번호를 이어서 조회·잠금
      const s = sres;
      const row = s.http === 200 ? (s.body.uncertain_rows || []).find((x) => x && x.command_id !== P.mine?.id) : null;
      const u = row?.command_id;
      if (u && P.watch?.id !== u) P.watch = { id: u, waypoint: row.waypoint_id, map: row.map_revision, r: null, error: null, comm: 'unconfirmed', lock: null, observed: true };
      if (u) {
        take('watch', 'get', await call('GET', `/api/nav/commands/${encodeURIComponent(u)}`), u); }
    }
  } finally { busy = false; render(); if (P.test) testState(); }
}

// ------------------------------------------------------------ 그리기
function shown() {   // 보여 줄 명령: 내 명령이 안 끝났으면 내 것, 아니면 A의 활성(다른 단말) 명령, 없으면 내 마지막 명령
  if (P.mine && !N.isDone(P.mine)) return P.mine;
  return P.watch || P.mine;
}

function view(c) {
  const V = { where: ['', '이동 가능'], say: '목적지를 고르세요', sub: '목적지를 고르고 이동 요청을 누르세요. 로봇은 지금 있는 곳에서 출발합니다.', nc: '', note: '' };
  if (!c) return V;
  const wp = c.waypoint || '?', mineTxt = c.observed ? ' (다른 기기 요청)' : '';
  if (c.lock) return { ...V, where: ['bad', '결과 확인 필요'], say: '이동 결과를<br>확인해야 해요', sub: '화면을 잠갔어요. 관제 담당자에게 알려 주세요.', nc: 'bad' };
  if (c.error) return c.error.reason === 'retired_command'
    ? { ...V, where: ['warn', '요청 종료'], say: '이 요청은<br>종료됐어요', sub: esc(REASON.retired_command), nc: 'warn', note: '이동이 필요하면 다시 요청해 주세요.' }
    : { ...V, where: ['bad', `${esc(wp)} 요청 거절`], say: '요청이<br>거절됐어요', sub: esc(REASON[c.error.reason] || '요청을 처리하지 못했어요. 관제 담당자에게 알려 주세요.'), nc: 'bad',
      note: '이동이 필요하면 다시 요청해 주세요.' };
  if (c.comm === 'sending') return { ...V, where: ['', `${esc(wp)} 요청 보내는 중`], say: `<b>${esc(wp)}</b>${josa(wp)}<br>요청하고 있어요`, sub: '응답을 기다리는 중입니다. 다시 누르지 않아도 됩니다.' };
  if (!c.r && c.comm === 'unconfirmed') return { ...V, where: ['warn', `${esc(wp)} 결과 미확인`], say: '요청 결과를<br>확인하고 있어요',
    sub: '응답을 받지 못했어요. 같은 요청의 결과를 계속 확인하고 있으니 다시 누르지 마세요.', nc: 'warn' };
  // 가이드 A-5: 접수 여부가 불분명한 404 는 ID 를 보존하고 재조회 + 관제 안내. 브라우저에서 재송신·새 ID 발급 없음
  if (!c.r && c.comm === 'not_found') return { ...V, where: ['warn', `${esc(wp)} 접수 확인 안 됨`], say: '요청을<br>찾지 못했어요',
    sub: '요청이 전달되지 않았을 수 있어요. 결과를 계속 확인하고 있으니 다시 요청하지 마세요.', nc: 'warn',
    note: '관제 담당자에게 알려 주세요.' };
  if (c.comm === 'lost') return { ...V, where: ['bad', `${esc(wp)} 이동 기록 없음`], say: '이동 기록을<br>찾지 못했어요',
    sub: '로봇이 움직이고 있을 수 있어요. 로봇 위치를 확인하고 관제 담당자에게 알려 주세요. 자동으로 다시 보내지 않습니다.', nc: 'bad' };
  // 다른 기기의 이동을 처음 조회하는 동안은 영수증(r)이 아직 없다 — 상태를 단정하지 않는다
  if (!c.r) return { ...V, where: ['', '이동 상태 확인 중'], say: '이동 상태를<br>확인하고 있어요', sub: '진행 중인 이동의 상태를 불러오고 있어요. 잠시 기다려 주세요.' };
  // E 연결이 끊기면 render()가 '연결 끊김 · … (마지막 확인)'을 붙이므로 여기서는 덧붙이지 않음 (중복 방지)
  const st = c.r.state, unc = c.comm !== 'unconfirmed' || (!P.conn && !P.replay) ? '' : P.aDown ? ' · 서버 응답 없음 (마지막 확인)' : ' · 연결 확인 중 (마지막 확인)';
  const T = {
    ACCEPTED: ['', `${esc(wp)} 이동 접수됨${unc}`, `<b>${esc(wp)}</b>${josa(wp)}<br>이동 접수됨`, '접수는 출발·도착이 아닙니다. 주행이 시작되면 이 화면이 바뀝니다.'],
    NAVIGATING: ['', `${esc(wp)}${josa(wp)} 이동 중${unc}`, `<b>${esc(wp)}</b>${josa(wp)}<br>이동 중`, '로봇이 움직이는 동안 주변을 비워 주세요. 도착이 확인되면 이 화면이 바뀝니다.'],
    WAITING_OBSTACLE: ['warn', `장애물 대기${unc}`, '장애물 때문에<br>기다리고 있어요', '앞에 장애물이 있어 멈춰 있어요. 길을 비워 주면 다시 움직입니다.'],
    CANCELING: ['warn', `취소 처리 중${unc}`, '취소를<br>처리하고 있어요', '취소 요청을 받았어요. 로봇이 멈출 때까지 기다려 주세요.'],
    ARRIVED: ['ok', `${esc(wp)} 도착`, `<b>${esc(wp)}</b>에<br>도착했습니다`, wp === 'HOME' ? 'HOME 복귀가 확인됐습니다.' : 'HOME 복귀나 다른 목적지는 새 요청으로 보냅니다. 자동으로 출발하지 않습니다.'],
    FAILED: ['bad', `${esc(wp)} 이동 실패`, '이동에<br>실패했어요', '다음 이동은 관제 담당자가 확인한 뒤에 할 수 있어요. 관제 담당자에게 알려 주세요.'],
    CANCELED: ['warn', `${esc(wp)} 이동 취소됨`, '이동이<br>취소됐어요', '재승인 대기 — 관제 담당자가 로봇이 멈춘 것을 확인하고 다시 승인하면 다음 이동을 할 수 있어요.'],
    REVIEW: ['bad', `관제 확인 대기${unc}`, '관제 확인을<br>기다리고 있어요', `${esc(wp)} 이동 결과를 확인하지 못했어요. 로봇은 자동으로 다시 출발하지 않습니다. 현장 확인을 기다려 주세요.`],
    CLOSED_UNCONFIRMED: ['warn', '결과 미확인으로 종료', '이전 이동은<br>종료됐어요', `현장 확인 뒤 종료했어요. ${esc(wp)}에 도착한 것으로 보지 않습니다. 로봇 위치를 확인한 뒤 다시 요청하세요.`],
  }[st] || ['', '상태 확인 중', '상태를<br>확인하고 있어요', ''];
  return { ...V, where: [T[0], T[1] + mineTxt], say: T[2], sub: T[3], nc: T[0] === 'bad' ? 'bad' : '' };
}

const LOCK = { offline: ['bad', '연결 끊김 — 새 이동 잠금'], no_context: ['', '로봇 상태 확인 중'],
  pose: ['bad', '위치 미확인 — 새 이동 잠금'], busy: ['', '다른 이동 진행 중 — 새 이동 잠금'],
  owner_busy: ['', '물류 운행 중 — 새 이동 잠금'], review: ['bad', '관제 확인 대기 — 새 이동 잠금'],
  not_ready: ['', '출발 준비 전 — 새 이동 잠금'], cargo: ['', '적재함에 짐 있음 — 새 이동 잠금'],
  cargo_unknown: ['bad', '적재함 센서 확인 필요 — 새 이동 잠금'], mine_open: ['', ''], sending: ['', ''] };

function render() {
  if (!P.cfg) return;
  const ctx = P.ctx?.body, modeOk = !!P.ctx?.modeOk, c = shown();
  window.navBusy = !!ctx?.active_command_id || !!(P.mine && !N.isDone(P.mine));   // 인계 화면 안에 띄웠을 때: 이동 중이면 내리지 않게
  queueMicrotask(drawNavMap);   // 위치 갱신마다 지도 다시 그림 (현재 위치 글자가 바뀐 뒤)
  let [can, why] = P.replay ? [false, null] : N.canRequest(ctx, gate(), { conn: P.conn, sending: P.sending, modeOk });
  const cargo = P.esum?.cargo;   // 짐이 실려 있으면 무적재 이동을 열지 않는다 [화면 잠금] — 물류를 끝내고 칸을 비운 뒤에만
  if (can && !P.replay && cargo?.known && (cargo.loaded || cargo.unknown)) [can, why] = [false, cargo.loaded ? 'cargo' : 'cargo_unknown'];
  const aDown = P.conn && P.aDown && !P.replay;   // 웹 서버는 응답하지만 A 상태를 못 받음
  $('conn').className = `conn ${(P.conn && !aDown) || P.replay ? '' : 'off'}`;
  $('conn').textContent = P.replay ? '예제 재생' : !P.conn ? '연결 끊김' : aDown ? '서버 응답 없음' : '연결됨';
  $('mode').textContent = `${P.cfg.nav_mode}${ctx && !modeOk ? ` ≠ ${ctx.mode}` : ''}`;
  $('mode').classList.toggle('hide', !P.test && (!ctx || modeOk));   // 운영 화면에는 모드가 어긋날 때만
  $('map').textContent = ctx?.map_revision ? `지도 ${ctx.map_revision}` : '지도 미확인';
  $('map').classList.toggle('hide', !P.test);
  const pose = ctx?.current_pose;
  // 물류 쪽이 재시작으로 위치를 잃었으면(#56 robot 없음) 무적재 좌표가 있어도 '위치 미확인' — HOME 등으로 가정하지 않는다
  const posLost = restartLost(P.snap?.a_state);
  const poseKnown = P.conn && modeOk && !posLost && pose?.frame_id === 'map'
    && Number.isFinite(pose.x_m) && Number.isFinite(pose.y_m);
  const moving = unsettled() || !!ctx?.active_command_id;
  const hereWp = poseKnown && !moving ? coordStop(ctx) : null;
  const uncertain = ['REVIEW', 'CLOSED_UNCONFIRMED'].includes(gate()?.r?.state) || gate()?.comm === 'unconfirmed';
  $('here').textContent = !ctx ? (aDown ? '확인 불가 (서버 응답 없음)' : '-') : !poseKnown ? '위치 미확인'
    : moving ? (uncertain ? '도착 미확인' : '이동 중') : hereWp || '지점 미확인';
  $('here-lbl').textContent = $('here').textContent === '위치 미확인' ? '로봇' : '현재 위치';   // '현재 위치 위치 미확인'으로 겹치지 않게
  $('pose').textContent = poseKnown && P.test ? `추정 위치 x ${pose.x_m.toFixed(2)} m · y ${pose.y_m.toFixed(2)} m · ${pose.frame_id}` : '';
  // 도착 영수증은 그때의 결과다. 로봇이 지금 그 지점에 있다고 볼 근거가 없으면(A 재시작·물류로 이동·위치 미확인) 큰 글씨에도 '도착'을 남기지 않는다.
  // 좌표 흔들림으로 깜빡이지 않게, 다른 지점에 있거나 0.6 m 넘게 떨어졌을 때만 지운다. 연결이 끊긴 동안은 '(마지막 확인)'으로 그대로 둔다
  // 지도 버전이 A와 다르면 좌표를 비교할 수 없다 (다른 지도의 S1과 거리를 재면 도착 표시가 바로 지워짐)
  const dm = MAP.meta || P.cfg.mock_map, st = dm?.revision && dm.revision === ctx?.map_revision ? dm.stops?.[c?.waypoint] : null;
  const away = poseKnown && ((hereWp && hereWp !== c?.waypoint)
    || (Number.isFinite(st?.x) && Math.hypot(pose.x_m - st.x, pose.y_m - st.y) > 2 * ARR_TOL_M));
  const past = !!ctx && P.conn && modeOk && !P.replay && c?.r?.state === 'ARRIVED' && !c.lock && !moving && (!poseKnown || away);
  let v = view(past ? null : c);
  // 보여 줄 명령이 끝났거나 없는데 A가 막고 있으면 '이동 가능' 대신 막힌 이유를 크게 보인다
  const blk = v.say === '목적지를 고르세요' && !P.replay ? ctx?.blocked_reason : null;   // 결과(취소·도착 등) 표시는 그대로 두고 대기 화면만 바꿈
  const logiIdle = !!P.snap?.a_connected && !!P.snap.a_state && !P.snap.a_state.run_authorized && !P.snap.a_state.recovery_required;
  const ask = blk === 'owner_busy' ? waitingHandoff(P.snap) : null;   // 물류 인계 대기면 할 일을 크게
  if (ask) v = { ...v, where: ['warn', `로봇이 물류 운행 중 · ${ask.wp} 도착`], say: `${ask.slot}${ask.kind}<br>확인해 주세요`,
    sub: '아래 버튼으로 인계 화면에서 확인을 눌러 주세요. 물류 운행이 끝나면 무적재 이동이 열립니다.', nc: 'warn' };
  else if (blk === 'owner_busy' && !ctx.active_command_id && restartLost(P.snap?.a_state)) v = { ...v, where: ['bad', '물류 운행 멈춤 · 로봇 위치 미확인'],
    say: '관제 담당자에게<br>알려 주세요', sub: '로봇 시스템이 다시 시작돼 이전 물류 운행이 멈춘 채 남아 있어요. 기다려도 저절로 풀리지 않아요.', nc: 'bad' };
  else if (blk === 'owner_busy' && !ctx.active_command_id && P.snap?.a_state?.recovery_required) v = { ...v, where: ['bad', '물류 운행 멈춤 · 관제 확인 중'],
    say: '관제 담당자에게<br>알려 주세요', sub: '물류 운행이 멈춘 채 관제 확인을 기다리고 있어요. 로봇 위치·준비 신호가 돌아와도 저절로 풀리지 않을 수 있어요.', nc: 'bad' };
  else if (blk === 'owner_busy' && !ctx.active_command_id && logiIdle)   // A 는 점유를 알리는데 물류는 실행 중이 아님 — '물류 운행 중'이라 단정하지 않는다
    v = { ...v, where: ['warn', '다른 작업이 기체를 쓰는 중'], say: '지금은 새 이동을<br>요청할 수 없어요',
      sub: '로봇 관리 서버가 다른 작업으로 기체를 쓰고 있다고 알려 왔어요. 끝나면 자동으로 풀립니다. 오래가면 관제 담당자에게 알려 주세요.', nc: 'warn' };
  else if (blk === 'owner_busy' && !ctx.active_command_id) v = { ...v, where: ['warn', '로봇이 물류 운행 중'], say: '지금은 새 이동을<br>요청할 수 없어요',
    sub: '물류 운행(배송·인계·HOME 복귀)이 끝나면 다시 요청할 수 있어요. 이 화면에서 기다리면 자동으로 풀립니다.', nc: 'warn' };
  else if (blk === 'not_ready' && P.esum?.lock === 'nav_needs_approval') v = { ...v, where: ['warn', '이전 이동 취소·실패 — 재승인 대기'], say: '지금은 새 이동을<br>요청할 수 없어요',
    sub: '이전 이동이 취소되거나 실패했어요. 관제 담당자가 로봇이 멈춘 것을 확인하면 다시 요청할 수 있어요.', nc: 'warn' };
  else if (blk === 'not_ready' || blk === 'review') v = { ...v, where: ['warn', blk === 'review' ? '관제 확인 필요' : '출발 준비 전'], say: '지금은 새 이동을<br>요청할 수 없어요',
    sub: blk === 'review' ? '관제 담당자가 이전 이동 결과를 확인해야 해요. 관제 담당자에게 알려 주세요.' : '로봇의 출발 준비가 아직이에요. 관제 담당자에게 확인해 주세요.', nc: 'warn' };
  // A 는 적재·센서 미확인도 not_ready 로 막는다 — 적재함이 그 이유를 보여 주면 구체적으로 안내한다 (재승인 대기가 아닐 때)
  if (why === 'not_ready' && !P.replay && P.esum?.lock !== 'nav_needs_approval' && cargo?.known && (cargo.loaded || cargo.unknown)) {
    why = cargo.loaded ? 'cargo' : 'cargo_unknown';
    if (v.where?.[1] === '출발 준비 전') v = { ...v, say: '목적지를 고르세요' };
  }
  if ((why === 'cargo' || why === 'cargo_unknown') && v.say === '목적지를 고르세요') v = why === 'cargo'
    ? { ...v, where: ['warn', `적재함에 짐이 있어요${cargo.slots?.length ? ` (${cargo.slots.join('·')}번 칸)` : ''}`], say: '지금은 새 이동을<br>요청할 수 없어요',
      sub: '짐이 실린 채로는 무적재 이동을 할 수 없어요. 인계 화면에서 하역을 마치고 칸을 비우면 자동으로 풀립니다.', nc: 'warn' }
    : { ...v, where: ['bad', '적재함 상태 확인 필요'], say: '지금은 새 이동을<br>요청할 수 없어요',
      sub: '칸 센서 신호를 받지 못해 짐이 있는지 알 수 없어요. 관제 담당자에게 알려 주세요.', nc: 'bad' };
  if (past && !poseKnown && v.say === '목적지를 고르세요') v = { ...v, where: ['bad', '로봇 위치 미확인'], say: '로봇 위치를<br>확인하고 있어요',
    sub: '위치가 확인될 때까지 새 이동을 요청할 수 없어요. 오래가면 관제 담당자에게 알려 주세요.', nc: 'bad' };
  // 물류 운행 중이거나 짐이 있으면 인계 화면으로 가는 버튼
  $('tohandoff').classList.toggle('hide', P.replay || !(why === 'cargo' || why === 'cargo_unknown' || (blk === 'owner_busy' && !ctx?.active_command_id && !logiIdle)));
  $('tohandoff').textContent = ask ? `${ask.slot}${ask.kind} 확인하러 가기` : '적재·하역 화면으로';
  $('tohandoff').classList.toggle('go', !!ask);
  const off = !P.conn && !P.replay;
  $('where').className = `where ${off ? 'bad' : v.where[0]}`;
  $('where').innerHTML = off ? `연결 끊김 · ${v.where[1]}${c ? ' (마지막 확인)' : ''}` : v.where[1];
  $('say').innerHTML = v.say; $('sub').innerHTML = v.sub;
  $('other').textContent = P.mine && !N.isDone(P.mine) && ctx?.active_command_id && ctx.active_command_id !== P.mine.id
    ? '다른 기기에서 요청한 이동이 진행 중이에요.' : '';
  $('ids').textContent = c && P.test ? `요청 ${c.id.slice(0, 12)}… · 목표 ${short(c.r?.goal_uuid)} · r${c.r?.revision ?? '-'} · 지도 ${c.map || '-'}` : '';
  // 목적지: A가 준 지점만 (HOME 은 따로)
  const wps = (ctx?.waypoints || []).filter((w) => w !== 'HOME');
  // 이미 그 지점에 있으면(도착 확인 뒤 0.3 m 안에 그대로, 또는 같은 지도에서 표시 좌표 0.3 m 안) 그 지점으로는 보내지 않는다
  // 상태 조회가 잠깐 실패한 동안(ctx 없음)은 고른 목적지를 지우지 않는다 (버튼은 잠김). 그 사이 지도가 바뀌었으면 지운다
  if (ctx && P.pick && (!wps.includes(P.pick) || P.pick === hereWp || (P.pickMap && P.pickMap !== ctx.map_revision))) P.pick = null;
  if (ctx) P.pickMap = P.pick ? ctx.map_revision : null;
  if (!P.pick && wps.length === 1 && wps[0] !== hereWp) P.pick = wps[0];   // 목적지가 하나면 미리 고르고, 여럿이면 사용자가 고른다 (특정 지점 이름에 기대지 않음)
  const html = wps.map((w) => `<button class="stop ${w === P.pick ? 'on' : ''}${w === hereWp ? ' here' : ''}" data-wp="${esc(w)}">${esc(w)}${w === hereWp ? '<small>현재</small>' : ''}</button>`).join('') || '<span class="muted">지점 없음</span>';
  if ($('stops').dataset.html !== html) { $('stops').innerHTML = html; $('stops').dataset.html = html;
    $('stops').querySelectorAll('button').forEach((b) => b.onclick = () => { P.pick = b.dataset.wp; render(); }); }
  $('stops').querySelectorAll('button').forEach((b) => { b.disabled = !can || b.dataset.wp === hereWp; });
  const go = $('go');
  go.className = `btn ${P.sending ? 'busy' : ''}`;
  go.innerHTML = P.sending ? '<span class="spin"></span>확인 중' : can && P.pick ? `현재 위치 → ${esc(P.pick)} 이동 요청` : can && hereWp && wps.every((w) => w === hereWp) ? `지금 ${esc(hereWp)}에 있어요` : can ? '목적지를 고르세요' : !N.isDone(gate()) ? (gate()?.r ? '이동이 끝나면 새 요청 가능' : '요청 결과 확인 중') : '이동 요청';
  go.disabled = !can || !P.pick;
  $('home').disabled = !can || !(ctx?.waypoints || []).includes('HOME') || hereWp === 'HOME';
  $('home').textContent = hereWp === 'HOME' ? '지금 HOME에 있어요' : 'HOME 복귀 요청';
  const cc = N.canCancel(ctx, c, { conn: P.conn, canceling: P.canceling, modeOk });
  // 이동 중인데 A·웹 연결이 없어 취소를 보낼 수 없으면 버튼을 숨기지 않고 잠근 채 이유를 보인다
  const cancelWait = !cc && !P.canceling && !P.replay && (!P.conn || aDown) && c && c.r && N.CANCELLABLE.has(c.r.state);
  $('cancel').classList.toggle('hide', !(cc || P.canceling || cancelWait)); $('cancel').disabled = !cc;
  $('cancel').textContent = P.canceling ? '취소 요청 중…' : cancelWait ? '연결되면 취소 가능' : '이동 취소';
  $('back').classList.toggle('hide', !EMBED || window.navBusy || !$('cancel').classList.contains('hide'));   // 인계 화면 안에서만, 이동 중엔 취소가 그 자리
  const lk = aDown && why === 'no_context' ? ['bad', '로봇 관리 서버 응답 없음 — 새 이동·취소 잠금 (연결되면 자동으로 다시 확인)']
    : !modeOk && ctx ? ['bad', `운영 모드(${ctx.mode} ≠ ${P.cfg.nav_mode})가 맞지 않아 잠금 — 관제 담당자에게 알려 주세요`]
    : why === 'not_ready' && P.esum?.lock === 'nav_needs_approval' ? ['warn', '이전 이동 취소·실패 — 재승인 대기']   // 같은 휴대폰에서 결과를 보고 있어도 잠금 이유를 같이
    : why === 'owner_busy' && P.snap?.a_state?.recovery_required ? ['bad', '물류 운행 멈춤 — 새 이동 잠금']   // 재시작·신호 끊김으로 멈춘 물류를 '운행 중'이라 하지 않음
    : why === 'owner_busy' && logiIdle && !ctx?.active_command_id ? ['', '다른 작업이 기체 사용 중 — 새 이동 잠금']
    : LOCK[why] || ['', ''];
  $('lockline').className = `lockline ${lk[0]}`; $('lockline').textContent = P.replay ? '예제 재생 중 (조작 잠금)' : lk[1];
  $('note').className = `note ${v.nc}`; $('note').textContent = v.note || (c?.r && N.TERMINAL.has(c.r.state) ? '' : '');
  if (!$('log').classList.contains('hide'))
    $('log-rows').innerHTML = P.log.map((x) => `<li><span class="t">${x.t}</span><span>${esc(x.text)}</span></li>`).join('') || '<li><span></span><span class="muted">기록 없음</span></li>';
}

// ------------------------------------------------------------ 진행자 도구 (?test=1)
async function testState() { try { $('tstate').textContent = JSON.stringify((await call('POST', '/api/nav/mock/state', {})).body, null, 1); } catch { /* 무시 */ } }
async function setupTools() {
  if (!P.cfg.mock) return;
  $('tools').classList.remove('hide');
  document.querySelectorAll('[data-m]').forEach((b) => b.onclick = async () => {
    await call('POST', `/api/nav/mock/${b.dataset.m}`, b.dataset.b ? JSON.parse(b.dataset.b) : {});
    if (b.dataset.m === 'reset') { P.mine = P.watch = null; P.log = []; save(); }
    tick();
  });
  $('retire').onclick = async () => { if (P.mine) await call('POST', '/api/nav/mock/retire', { command_id: P.mine.id }); tick(); };
  const ex = (await call('POST', '/api/nav/mock/examples', {})).body;
  $('ex').innerHTML = ex.map((e, i) => `<button data-i="${i}" title="${esc(e.label || `${e.command_id} → ${e.request?.waypoint_id}`)}">${e.no}</button>`).join('');
  $('ex').querySelectorAll('button').forEach((b) => b.onclick = () => {
    if (!P.replay) { P.replay = true; P.mine = P.watch = null;
      P.ctx = { seq: 1e9, modeOk: true, body: { mode: P.cfg.nav_mode, map_revision: 'classroom-example-01', waypoints: ['S1', 'HOME'],
        current_pose: { frame_id: 'map', x_m: 2.2, y_m: 2.35, yaw_rad: 0 }, ready: true, blocked_reason: null, active_command_id: null, can_cancel: false } };
      note('예제 재생 시작 (서버 조회 멈춤)'); }
    const e = ex[+b.dataset.i];
    let msg;
    if (e.kind === 'submit') {
      const q = e.request;
      if (N.isDone(P.mine) && (!P.mine || P.mine.id !== q.command_id)) {
        P.mine = N.newCommand(P.mine, q.waypoint_id, q.map_revision, q.command_id);
        take('mine', 'submit', { http: e.http, body: e.body }, q.command_id); msg = P.log[0]?.text;
      } else if (P.mine && P.mine.id === q.command_id && (q.waypoint_id !== P.mine.waypoint)) {
        take('mine', 'submit', { http: e.http, body: e.body }, q.command_id); msg = `${q.command_id}(${q.waypoint_id}) ${e.body.reason || e.body.state} — 기존 영수증 유지`;
      } else if (P.mine && P.mine.id === q.command_id) {
        take('mine', 'submit', { http: e.http, body: e.body }, q.command_id); msg = P.log[0]?.text;
      } else { msg = `${q.command_id}(${q.waypoint_id}) ${e.body.reason || e.body.state} — 지금 요청 ${P.mine.id} 유지`; note(msg); }
    } else { take('mine', 'get', { http: e.http, body: e.body }, e.command_id); msg = P.log[0]?.text; }
    $('ex-note').textContent = `예제 ${e.no}: ${msg || '변화 없음'}`; b.classList.add('done'); render();
  });
  $('ex-clear').onclick = () => { P.replay = false; P.mine = P.watch = null; P.ctx = null; save();
    $('ex').querySelectorAll('button').forEach((x) => x.classList.remove('done')); $('ex-note').textContent = ''; tick(); };
}

// 서버가 상태 변화를 알리면(PC 미션 실행·인계 등) 1초를 기다리지 않고 바로 다시 조회. 조회 주기는 그대로 두고 앞당기기만 한다
// 같은 알림에 실린 물류 상태(A 미션·적재함)를 받아 '물류 운행·적재함' 칸에 보여 준다 (보기 전용 — 인계 확인은 인계 화면에서)
function listen() {
  let ws;
  try { ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`); } catch { setTimeout(listen, 3000); return; }
  ws.onmessage = (e) => {
    try { const f = JSON.parse(e.data); if (!P.snap || !(f.read_id < P.snap.read_id)) { P.snap = f; P.snapAt = Date.now(); } } catch { /* 형식 밖 */ }
    renderOps();
    if (!P.replay) setTimeout(tick, 0);
  };
  ws.onclose = () => { P.snapAt = 0; renderOps(); setTimeout(listen, 3000); };
}

// A 재시작으로 물류 기록·위치를 잃은 정지 (common.js recoveryKind 의 restart 와 같은 조건)
const restartLost = (a) => !!a?.recovery_required && (!a.recovery_reason || a.recovery_reason === 'restart')
  && !(a.steps || []).length && !a.current_goal?.waypoint_id && !a.robot;
const jobNo = (id) => (id ? `주문 #${String(id).replace(/^JOB-/, '').slice(-4).toUpperCase()}` : '');
function tripView(s) {
  const a = s.a_state || {}, steps = a.steps || [], goal = a.current_goal, b = a.bag_slots;
  if (!s.a_connected) return ['bad', '물류 상태 확인 불가 (로봇 관리 서버 응답 없음)'];
  const step = goal?.step_id ? steps.find((x) => x.step_id === goal.step_id) : null;
  const kind = step?.kind === 'PICKUP' ? '적재' : step?.kind === 'DROPOFF' ? '하역' : '';
  const slot = b?.target_slot ? `${b.target_slot}번 칸 ` : '';
  const left = steps.filter((x) => x.status !== 'completed').length;
  const rest = left > 1 ? ` · 남은 인계 ${left - 1}건` : '';
  if (a.recovery_required) return ['bad', restartLost(a)
    ? '물류 운행 멈춤 — 로봇 시스템 재시작, 로봇 위치 미확인 (관제 확인 전까지 잠금)' : '물류 운행 멈춤 — 관제 확인 중'];
  if (a.mission_status === 'completed') return ['ok', '물류 운행 끝 (모든 인계 완료)'];
  if (step && a.waiting_confirmation && step.status === 'waiting_confirmation')
    return ['warn', `${step.waypoint_id} 도착 · ${slot}${kind} 확인 대기 (${jobNo(step.job_id)}) — 인계 화면에서 확인`];
  if (step) return ['', `${toWp(step.waypoint_id)} 가는 중 · 도착하면 ${slot}${kind} (${jobNo(step.job_id)})${rest}`];
  if (goal || (a.run_authorized && a.mission_status === 'returning_home')) return ['', `${toWp(goal?.waypoint_id || 'HOME')} 복귀 중 · 모든 인계 완료`];
  if (a.run_authorized && a.mission_status === 'active') return ['', `다음 지점 준비 중${rest}`];
  const jobs = new Set(steps.map((x) => x.job_id)).size;
  if (steps.length) return ['idle', `주문 ${jobs}건 · 관제 실행 전`];
  return ['idle', '물류 운행 없음'];
}
// ------------------------------------------------------------ 지도 + 로봇 위치 (E 서버가 준 지도 위에 A 의 current_pose 를 찍기만 한다)
const MAP = { meta: null, img: null, W: 0, H: 0 };
async function loadNavMap() {
  try {
    const meta = await (await fetch('/api/nav/map', { cache: 'no-store' })).json();
    if (!meta.available) return;
    const buf = new Uint8Array(await (await fetch(meta.image_url)).arrayBuffer());
    let i = 0; const tok = [];
    while (tok.length < 4) {                                  // PGM 머리: P5 W H maxval (# 주석 무시)
      while (/\s/.test(String.fromCharCode(buf[i]))) i++;
      if (buf[i] === 35) { while (buf[i] !== 10) i++; continue; }
      let t = ''; while (i < buf.length && !/\s/.test(String.fromCharCode(buf[i]))) t += String.fromCharCode(buf[i++]);
      tok.push(t);
    }
    i++;
    if (tok[0] !== 'P5') return;
    const W = +tok[1], H = +tok[2], max = +tok[3];
    const off = document.createElement('canvas'); off.width = W; off.height = H;
    const c2 = off.getContext('2d'), img = c2.createImageData(W, H);
    for (let k = 0; k < W * H; k++) {
      const p = Math.round(buf[i + k] * 255 / max);   // 지도 파일(PGM) 회색값 그대로 — 따로 색칠하지 않음 (PC 운행 지도와 같음)
      img.data.set([p, p, p, 255], k * 4);
    }
    c2.putImageData(img, 0, 0);
    Object.assign(MAP, { meta, img: off, W, H });
    $('mapbox').classList.remove('hide');
    $('mapbox').onclick = () => { $('mapbox').classList.toggle('big'); drawNavMap(); };
    new ResizeObserver(() => drawNavMap()).observe($('mapbox'));
    drawNavMap();
  } catch { /* 지도 없이도 이동은 된다 */ }
}
function drawNavMap() {
  if (!MAP.img) return;
  const box = $('mapbox'), cv = $('navmap'), dpr = window.devicePixelRatio || 1;
  const bw = box.clientWidth, bh = box.clientHeight;
  box.classList.toggle('tiny', bh < 48 && !box.classList.contains('big'));   // 자리가 없으면(물류 칸이 있는 낮은 화면) 지도 생략
  if (!bw || !bh) return;
  cv.width = Math.round(bw * dpr); cv.height = Math.round(bh * dpr);
  const g = cv.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.imageSmoothingEnabled = false;
  const sc = Math.min(bw / MAP.W, bh / MAP.H), ox = (bw - MAP.W * sc) / 2, oy = (bh - MAP.H * sc) / 2;
  g.fillStyle = '#d6dbe1'; g.fillRect(0, 0, bw, bh);
  g.drawImage(MAP.img, ox, oy, MAP.W * sc, MAP.H * sc);
  const m = MAP.meta, ctx = P.ctx?.body, pose = ctx?.current_pose;
  const toPx = (x, y) => [ox + ((x - m.origin[0]) / m.resolution) * sc, oy + (MAP.H - (y - m.origin[1]) / m.resolution) * sc];
  const inMap = (px, py) => px >= ox && px <= ox + MAP.W * sc && py >= oy && py <= oy + MAP.H * sc;
  // 목적지 표시 (E 설정 좌표, 표시 전용). 고른 목적지는 진하게
  const offStops = [], sh = shown(), tgt = sh && !N.isDone(sh) && sh.waypoint ? sh.waypoint : P.pick;   // 가는 중이면 그 목적지, 아니면 고른 목적지
  g.font = `800 ${box.classList.contains('big') ? 15 : 11}px system-ui, sans-serif`; g.textBaseline = 'middle';
  for (const [id, st] of Object.entries(m.stops || {})) {
    const [sx, sy] = toPx(st.x, st.y), on = id === tgt;
    if (!inMap(sx, sy)) offStops.push(id);
    const s = box.classList.contains('big') ? 7 : 5;
    g.fillStyle = on ? '#0f766e' : '#f59e0b'; g.strokeStyle = '#fff'; g.lineWidth = 2;   // 고른 지점 = PC '현재 목표'와 같은 초록
    g.beginPath(); g.moveTo(sx, sy - s * 1.4); g.lineTo(sx + s, sy); g.lineTo(sx, sy + s * 1.4); g.lineTo(sx - s, sy); g.closePath(); g.fill(); g.stroke();
    const tw = g.measureText(id).width, lx = Math.min(Math.max(sx + s + 3, 2), bw - tw - 6), ly = Math.min(Math.max(sy, 9), bh - 9);
    g.fillStyle = 'rgba(255,255,255,.9)'; g.fillRect(lx - 2, ly - 7, tw + 4, 14);
    g.fillStyle = on ? '#0f766e' : '#92400e'; g.fillText(id, lx, ly);
  }
  let tag = '', warn = false;
  const sameMap = !ctx?.map_revision || ctx.map_revision === m.revision;
  if (!pose || !Number.isFinite(pose.x_m) || !Number.isFinite(pose.y_m)) { tag = '로봇 위치 확인 중'; warn = true; }
  else {
    const [px, py] = toPx(pose.x_m, pose.y_m);
    const inside = px >= ox && px <= ox + MAP.W * sc && py >= oy && py <= oy + MAP.H * sc;
    const r = Math.max(5, Math.min(10, 0.18 / m.resolution * sc));   // 로봇 반경 약 0.18 m
    g.globalAlpha = sameMap ? 1 : 0.45;
    g.fillStyle = '#2563eb'; g.strokeStyle = '#fff'; g.lineWidth = 2;   // 로봇 = PC 지도와 같은 파랑
    g.beginPath(); g.arc(px, py, r, 0, Math.PI * 2); g.fill(); g.stroke();
    if (Number.isFinite(pose.yaw_rad)) {   // 앞 방향
      g.strokeStyle = '#2563eb'; g.lineWidth = 3; g.beginPath(); g.moveTo(px, py);   // 앞 방향도 로봇과 같은 파랑
      g.lineTo(px + Math.cos(pose.yaw_rad) * r * 2.1, py - Math.sin(pose.yaw_rad) * r * 2.1); g.stroke();
    }
    g.globalAlpha = 1;
    if (!sameMap) { tag = '지도 버전 다름 · 위치 참고용'; warn = true; }
    else if (offStops.length) { tag = `${offStops.join('·')} 좌표가 지도 밖`; warn = true; }
    else if (!inside) { tag = '로봇 위치가 지도 밖'; warn = true; }
    else tag = `로봇 위치${$('here')?.textContent && $('here').textContent !== '-' ? ` · ${$('here').textContent}` : ''}`;
  }
  $('maptag').textContent = tag; $('maptag').className = `maptag${warn ? ' warn' : ''}`;
  box.title = `지도 ${m.revision}${ctx?.map_revision ? ` · 로봇 ${ctx.map_revision}` : ''} — 눌러서 ${box.classList.contains('big') ? '작게' : '크게'}`;
}

// 결과가 확정되지 않은 명령(진행 중·REVIEW·결과 미확인·404)이 있으면 좌표만으로 지점에 있다고 보지 않는다 (#56 lost-result: S1 좌표여도 도착 미확정)
function unsettled() {
  const c = gate();
  return !!c && (!N.isDone(c) || ['REVIEW', 'CLOSED_UNCONFIRMED'].includes(c.r?.state));
}
function coordStop(ctx) {
  const pose = ctx.current_pose, m = MAP.meta || P.cfg.mock_map;
  if (!m?.stops || !m.revision || ctx.map_revision !== m.revision) return null;
  const matches = (ctx.waypoints || []).filter((w) => {
    const st = m.stops[w];
    return Number.isFinite(st?.x) && Number.isFinite(st?.y)
      && Math.hypot(pose.x_m - st.x, pose.y_m - st.y) <= ARR_TOL_M;
  });
  return matches.length === 1 ? matches[0] : null;
}

function waitingHandoff(s) {
  const a = s?.a_state, goal = a?.current_goal;
  if (!s?.a_connected || !a?.waiting_confirmation || !goal?.step_id) return null;
  const step = (a.steps || []).find((x) => x.step_id === goal.step_id);
  if (!step || step.status !== 'waiting_confirmation') return null;
  return { wp: step.waypoint_id, slot: a.bag_slots?.target_slot ? `${a.bag_slots.target_slot}번 칸 ` : '', kind: step.kind === 'PICKUP' ? '적재' : '하역' };
}
function renderOps() {
  const s = P.snap, live = s && P.snapAt && Date.now() - P.snapAt < 8000;
  $('ops').classList.toggle('stale', !live);
  if (!s) { $('trip').className = 'trip idle'; $('trip').textContent = '물류 상태 확인 중'; $('slots').innerHTML = ''; return; }
  const [cls, text] = tripView(s);
  $('trip').className = `trip ${cls}`;
  $('trip').textContent = live ? text : `${text} (마지막 확인)`;
  const b = s.a_state?.bag_slots;
  if (!b || !Array.isArray(b.occupied)) { $('slots').innerHTML = '<div class="slot"><span class="i">적재함 센서 없음</span></div>'; return; }
  const goal = s.a_state.current_goal, cur = (s.a_state.steps || []).find((x) => x.step_id === goal?.step_id);
  $('slots').innerHTML = b.occupied.map((occ, i) => {
    const st = occ === true ? 'detected' : occ === false ? 'empty' : 'unknown';
    const job = (b.jobs || [])[i], tgt = b.target_slot === i + 1;
    const info = job ? jobNo(job) : tgt && cur?.kind === 'PICKUP' ? `${jobNo(cur.job_id)} 적재 예정` : '배정 없음';
    return `<div class="slot ${st}${tgt && goal ? ' target' : ''}"><span class="n">${i + 1}번 칸</span><span class="v">${{ detected: '감지됨', empty: '비어 있음', unknown: '확인 필요' }[st]}</span>
      <div class="i">${esc(info)}</div></div>`;
  }).join('');
}
setInterval(renderOps, 2000);

// ------------------------------------------------------------ 시작
(async () => {
  load();
  while (!P.cfg) {
    const r = await call('GET', '/api/nav/config');
    if (r.http === 200) P.cfg = r.body; else { $('conn').textContent = '연결 중'; await new Promise((ok) => setTimeout(ok, 2000)); }
  }
  if (P.cfg.store_id && P.store !== P.cfg.store_id) {
    // E DB가 달라져도 미확정 ID는 보존하고 tick()에서 A 결과를 다시 조회한다.
    if (N.isDone(P.mine)) P.mine = null;
    P.store = P.cfg.store_id; save();
  }
  $('go').onclick = () => request(P.pick);
  $('home').onclick = () => request('HOME');                 // HOME 은 별도 요청 (새 ID)
  $('cancel').onclick = cancel;
  $('logbtn').onclick = () => { $('log').classList.remove('hide'); render(); };
  $('logbtn').classList.toggle('hide', !P.test);         // 상세 기록(요청 번호·응답 코드)은 진행자 모드에서만
  $('log-close').onclick = () => $('log').classList.add('hide');
  if (P.mine && !N.isDone(P.mine)) note(`새로고침 — ${P.mine.id.slice(0, 8)} 상태부터 조회`);
  if (!P.cfg.available) { $('lockline').textContent = '지금은 이동 기능을 쓸 수 없어요. 관제 담당자에게 알려 주세요.'; }
  if (P.test) await setupTools();
  if (EMBED) document.body.classList.add('embed');
  $('back').onclick = () => window.parent?.navClose?.();   // 같은 화면(인계)으로 접기 — 새 창 없음
  loadNavMap();
  render(); tick(); setInterval(tick, 1000);
  listen();
})();
