// 직원용 키오스크: 첫 화면 → 운반 현황 확인 / 운반 등록. PC·휴대폰 주문 등록과 같은 서버 기능(/api/job-requests)과 같은 중복 방지(intent_id)를 쓴다.
// 화면 말은 "주문" 대신 "운반"으로 쓴다. 하는 일: 운반 등록, 건별 진행 표시. 하지 않는 일: 실행(출발) 승인, 적재·하역 확인, 취소.
const K = { view: 'home', ws: false, sock: null, snap: null, cfg: null, pick: null, drop: null, intent: null, sending: false, msg: '', seen: {}, touch: Date.now(), key: '' };
const STALE_MS = 6000, IDLE_MS = 60000, DONE_MS = 10000;   // 응답 끊김 · 고르다 만 선택 지우기 · 접수 안내 닫기
const el = (id) => document.getElementById(id);
const say = (t) => String(t || '').replace(/주문/g, '운반 요청').replace(/(^|\s)A가 /g, '$1로봇 서버가 ');   // PC·휴대폰과 같이 쓰는 안내 문구(common.js)를 이 화면 말로
const hhmm = (v) => { const d = new Date(v); return isNaN(d) ? '-' : `${String(d.getHours()).padStart(2, '0')}:${String(d.getMinutes()).padStart(2, '0')}`; };
function go_(view) {
  K.view = view;
  K.touch = Date.now();
  if (view === 'home' && !K.intent) { K.pick = K.drop = null; K.msg = ''; }
  if (view !== 'list') el('lookup').value = '';
  render();
  window.scrollTo(0, 0);
}
// 로봇 위치: A 가 준 값만 쓴다. 지점 이름 → 도착 확인 대기 지점 → 가는 중 → 모르면 '위치 미확인' (HOME 으로 가정하지 않음)
function place(a, live, nav) {
  const g = a.current_goal;
  if (!live || a.recovery_required || motionUnconfirmed(a)) return [a.robot?.at && live ? a.robot.at : '위치 미확인', !(a.robot?.at && live)];
  if (a.robot?.at) return [a.robot.at, false];
  if (g?.waypoint_id && a.waiting_confirmation) return [g.waypoint_id, false];
  if (g?.waypoint_id && a.run_authorized) return [`${toWp(g.waypoint_id)} 이동 중`, false];
  if (nav?.active_command_id) return ['이동 중', false];   // 짐 없이 이동하는 중 (A 활성 명령)
  return a.robot ? ['정지 지점 밖', true] : ['위치 미확인', true];
}

function off() { K.sock = null; K.ws = false; render(); }
function connect() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  K.sock = ws; K.lastMsg = Date.now();
  ws.onclose = () => { if (K.sock !== ws) return; off(); setTimeout(connect, 2000); };
  ws.onmessage = (e) => { if (K.sock !== ws || !receiveFrame(K, JSON.parse(e.data))) return; K.ws = true; render(); };
}
setInterval(() => {
  if (K.sock && Date.now() - K.lastMsg > STALE_MS) { const old = K.sock; off(); try { old.close(); } catch { /* 이미 닫힘 */ } setTimeout(connect, 500); }
  if (K.view !== 'home' && !K.intent && !K.sending && Date.now() - K.touch > IDLE_MS) go_('home');   // 1분 동안 안 누르면 첫 화면으로 (고르다 만 선택도 지움)
}, 1000);

// 주문 한 건의 진행: A 단계 상태만으로 정한다. [칸 수(1~4), 문구, 모양]
function stage(job, a, live) {
  const st = (a.steps || []).filter((x) => x.job_id === job.job_id), p = st.find((x) => x.kind === 'PICKUP'), d = st.find((x) => x.kind === 'DROPOFF');
  if (!p || !d) {
    if (OPEN.includes(job.status)) return [0, '등록 결과 확인 중', 'warn'];
    if (job.status !== 'ACCEPTED') return [0, `등록 안 됨${job.reason ? ` · ${say(reasonKo(job.reason))}` : ''}`, 'warn'];
    return K.seen[job.job_id] === 4 ? [4, '전달 완료', ''] : null;   // 끝난 운행의 주문: 완료를 직접 본 것만 완료라고 한다
  }
  const s = d.status === 'completed' ? [4, '전달 완료', '']
    : d.status === 'waiting_confirmation' ? [3, `${job.dropoff} 도착 · 하역 확인 대기`, 'act'] : d.status === 'executing' ? [3, `${toWp(job.dropoff)} 운반 중`, 'act']
    : p.status === 'completed' ? [3, '로봇에 실림 · 운반 순서 대기', 'act'] : p.status === 'waiting_confirmation' ? [2, `${job.pickup} 도착 · 적재 확인 대기`, 'act']
    : p.status === 'executing' ? [2, `${toWp(job.pickup)} 가지러 가는 중`, 'act'] : a.run_authorized ? [1, '순서 대기 중', ''] : [1, a.auto_dispatch ? '배차 준비 중' : '관제 승인 대기', ''];
  if (s[0] < 4 && a.control_hold) return [s[0], a.control_hold.confirmed ? '관제 정지 중' : '정지 확인 중', 'warn'];
  if (s[0] < 4 && a.recovery_required) return [s[0], '관제에서 복구 확인 중', 'warn'];
  if (s[0] < 4 && motionUnconfirmed(a)) return [s[0], '운행 상태 확인 필요', 'warn'];
  return s[0] < 4 && !live ? [s[0], `${s[1]} (마지막 확인)`, 'warn'] : s;
}

function currentStep(a) {
  const id = a.current_goal?.step_id;
  return id && a.steps?.find((step) => step.step_id === id);
}

function orderGuide(a, live) {
  if (live && a.control_hold && !a.control_hold.confirmed) return '정지를 요청했습니다. 운행 상태를 확인하고 있습니다.';
  if (live && a.control_hold) return '관제 정지 중입니다. 운행이 재개되면 순서를 확인하세요.';
  if (!live || a.recovery_required || motionUnconfirmed(a) || a.handoff_requires_run)
    return '관제 PC에서 운행 상태를 확인해 주세요.';
  if (planFailed(a)) return '다음 방문 순서가 미확정입니다. 관제 담당자에게 알려 주세요.';
  if (!a.run_authorized && a.auto_dispatch) return '준비가 끝나면 수거지로 자동 출발합니다. 짐을 실은 뒤 휴대폰에서 확인하세요.';
  if (!a.run_authorized) return '관제 PC에서 출발을 승인하면 운반을 시작합니다.';
  const step = currentStep(a);
  if (!step) return '운행 중입니다. 운반 현황에서 수거 순서를 확인하세요.';
  const action = step.kind === 'PICKUP' ? '수거' : '전달';
  return `현재 목표 · #${shortJob(step.job_id)} ${step.waypoint_id} ${action}. 이번 인계 후 다음 순서를 확인하세요.`;
}

function render() {
  const s = K.snap, a = s?.a_state || {}, live = !!(K.ws && s?.a_connected);
  el('conn').className = `conn ${live ? '' : 'off'}`; el('conn').textContent = !K.ws ? '연결 끊김' : live ? '연결됨' : '로봇 서버 응답 없음';
  for (const v of ['home', 'new', 'list']) el(`v-${v}`).classList.toggle('hide', K.view !== v);
  document.body.classList.toggle('at-home', K.view === 'home');
  el('back').classList.toggle('hide', K.view === 'home'); el('back').disabled = K.sending;
  el('title').textContent = { home: '직원용 접수대', new: '수하물 운반 접수', list: '운반 현황 조회' }[K.view];
  const [at, unk] = place(a, live, s?.nav); el('here').textContent = at; el('here-lbl').textContent = at === '위치 미확인' ? '로봇' : '로봇 현재 위치'; el('here').className = unk ? 'unk' : '';
  if (!K.cfg || !s) return;
  const block = !K.ws ? '연결이 끊겨 등록할 수 없습니다. 잠시 기다려 주세요.' : say(orderBlock(a, s.a_connected));
  el('to-new').disabled = el('list-add').disabled = !live || K.sending || (!K.intent && !!block);
  el('done-add').disabled = !live || K.sending || !!K.intent || !!block;
  el('list-add').textContent = K.intent ? '등록 확인' : '＋ 운반 접수';
  const lock = K.sending || !!K.intent || !!block;
  const tiles = (box, ids, cur, other, set) => {
    const html = ids.map((id) => `<button class="stop ${id === cur ? 'on' : ''}" data-id="${esc(id)}" aria-pressed="${id === cur}" ${lock || id === other ? 'disabled' : ''}>${esc(id)}</button>`).join('');
    if (box.dataset.html === html) return;
    const focus = box.contains(document.activeElement) ? document.activeElement.dataset.id : null;
    box.innerHTML = html; box.dataset.html = html;
    if (focus) Array.from(box.children).find((b) => b.dataset.id === focus)?.focus({ preventScroll: true });
    box.querySelectorAll('button').forEach((b) => { b.onclick = () => { set(b.dataset.id === cur ? null : b.dataset.id); K.msg = ''; K.touch = Date.now(); render(); }; });
  };
  tiles(el('pick'), K.cfg.pickups, K.pick, K.drop, (v) => { K.pick = v; });
  tiles(el('drop'), K.cfg.dropoffs, K.drop, K.pick, (v) => { K.drop = v; });
  el('route-pick').textContent = K.pick || '미선택';
  el('route-drop').textContent = K.drop || '미선택';
  el('order-guide').textContent = orderGuide(a, live);
  if (el('done').open) el('done-guide').textContent = orderGuide(a, live);
  const go = el('go');
  go.disabled = K.sending || (K.intent ? !live : !!block || !K.pick || !K.drop);
  go.textContent = K.sending ? '등록 중…' : K.intent ? '등록됐는지 확인하기' : block ? '지금은 등록할 수 없습니다' : K.pick && K.drop ? '운반 접수하기' : '지점을 골라 주세요';
  el('msg').textContent = K.intent ? K.msg : block || K.msg;
  // 이번 운행의 운반 + 이 화면이 완료를 본 운반 + 결과를 모르는 운반
  const rows = [];
  // 로봇 서버가 응답하지 않으면 A 상태가 비어 온다 → 마지막으로 받은 상태로 현황을 보여준다 ('운반이 없다'고 하지 않음)
  // 재시작한 A 가 복구 확인 중이면서 단계를 비워 보내는 경우도 같다 (운반이 끝난 것이 아님)
  const lostSteps = a.recovery_required && !(a.steps || []).length, known_ = s.a_connected && !lostSteps;
  if (known_) K.lastA = a;
  const la = known_ ? a : { ...K.lastA, recovery_required: !!(lostSteps || K.lastA?.recovery_required) }, none = live && !lostSteps ? '진행 중인 운반이 없습니다' : '지금은 현황을 확인할 수 없습니다';
  // 웹 서버 등록 기록에 없어도 A 가 가진 운반은 보여준다 (웹 서버 기록이 새로 시작된 경우 — 등록 시각은 모르므로 '-')
  const reqs = [...(s.job_requests || [])], known = new Set(reqs.map((j) => j.job_id));
  for (const id of new Set((la.steps || []).map((x) => x.job_id))) if (id && !known.has(id)) reqs.push({ job_id: id, status: 'ACCEPTED', created_at: '', ...jobRoute({ a_state: la }, id) });
  for (const j of reqs) {
    if (!j.job_id) continue;
    const g = stage(j, la, live); if (!g) continue;
    if (g[0] === 4) K.seen[j.job_id] = 4;
    rows.push([j, g]);
  }
  const open = rows.filter(([, g]) => g[0] > 0 && g[0] < 4);
  // 같은 구간도 별개 운반이다. A가 처리 중인 번호를 접수 시각보다 우선한다.
  const current = currentStep(la);
  const rank = ([job, [n]]) => job.job_id === current?.job_id ? 0 : n === 4 ? 3 : n ? 1 : 2;
  rows.sort((x, y) => rank(x) - rank(y) || String(y[0].created_at).localeCompare(String(x[0].created_at)));
  const same = open.filter(([j]) => j.pickup === K.pick && j.dropoff === K.drop);
  const repeated = same.length > 0 && !lock;
  el('same-route').textContent = repeated
    ? `같은 구간 진행 중 · ${same.map(([j]) => '#' + shortJob(j.job_id)).join(', ')}` : '';
  if (repeated) go.textContent = '별도 수하물 추가 접수';
  el('count').textContent = open.length ? `진행 ${open.length}건` : '';
  el('home-count').textContent = open.length ? `진행 중인 운반 ${open.length}건${live ? '' : ' (마지막 확인)'}` : none;
  el('home-new').textContent = K.intent ? '등록됐는지 확인할 운반이 있습니다' : block || '수거 지점과 전달 지점을 선택합니다';
  const query = el('lookup').value.trim().replace(/^#/, '').toUpperCase();
  const result = query ? rows.filter(([j]) => shortJob(j.job_id).includes(query)) : rows;
  const empty = query && live && !lostSteps ? '해당 번호의 운반 기록이 없습니다.' : none;
  const slots = live && !lostSteps ? slotTiles(a) : null;
  el('jobs').innerHTML = result.slice(0, 30).map(([j, [n, t, c]]) => {
    const active = live && !lostSteps && j.job_id === current?.job_id;
    const slot = n !== 4 && slots?.find((tile) => tile.job === j.job_id || (active && tile.pending === j.job_id));
    const label = slot ? `${slot.n}번 칸${slot.pending ? ' 예정' : ' 배정'}` : '';
    return `<div class="job ${n === 4 ? 'fin' : c} ${active ? 'current' : ''}">
      <span class="tm">${esc(hhmm(j.created_at))}</span>
      <span class="no">#${esc(shortJob(j.job_id))}</span>
      <span class="rt">${esc(j.pickup)} → ${esc(j.dropoff)}</span>
      <span class="st">${active ? '<b>현재</b>' : ''}${esc(t)}</span>
      <span class="slot">${label}</span>
    </div>`;
  }).join('')
    || `<div class="empty">${empty}</div>`;
}

function keep(v) { K.intent = v; try { v ? sessionStorage.setItem(K.key, JSON.stringify(v)) : sessionStorage.removeItem(K.key); } catch { /* 저장 못 해도 진행 */ } }
async function send() {
  if (K.view !== 'new' || el('done').open || K.sending || !K.ws || !K.snap?.a_connected || el('go').disabled) return;
  const again = !!K.intent; K.sending = true;
  if (!again) keep({ intent_id: Array.from(crypto.getRandomValues(new Uint8Array(16)), (x) => x.toString(16).padStart(2, '0')).join(''), pickup: K.pick, dropoff: K.drop });
  render();
  const q = K.intent;
  try {
    let r = await api('/api/job-requests', { method: 'POST', body: JSON.stringify({ ...q, origin: 'kiosk' }) });
    if (again && r?.request_id === `req-${q.intent_id}` && OPEN.includes(r.status) && r.status !== 'RECOVERY_PENDING') r = await api(`/api/job-requests/${encodeURIComponent(r.request_id)}/retry`, { method: 'POST' });
    if (r?.request_id !== `req-${q.intent_id}` || !r.job_id || !['ACCEPTED', 'REJECTED', 'CONFLICT'].includes(r.status)) throw new Error('unknown');
    keep(null); K.pick = K.drop = null;
    if (r.status === 'ACCEPTED') {
      K.msg = ''; el('done-no').textContent = `#${shortJob(r.job_id)}`; el('done-rt').textContent = `${q.pickup} → ${q.dropoff}`;
      el('done-guide').textContent = el('order-guide').textContent;
      el('done').showModal();
      clearTimeout(K.doneT); K.doneT = setTimeout(() => close_('home'), DONE_MS);
    } else K.msg = `등록되지 않았습니다. ${say(reasonKo(r.reason)) || KO[r.status] || ''}`;
  } catch (e) {
    if (e.status === 422 || e.status === 409) { keep(null); K.msg = `등록되지 않았습니다. ${say(reasonKo(e.message))}`; }
    else K.msg = '등록됐는지 아직 모릅니다. 버튼을 눌러 확인해 주세요. 두 번 등록되지 않습니다.';
  } finally { K.sending = false; K.touch = Date.now(); await refresh(K); render(); }
}
function close_(view) { clearTimeout(K.doneT); el('done').close(); go_(view); }
el('done').oncancel = (e) => { e.preventDefault(); close_('home'); };
el('lookup').oninput = () => { K.touch = Date.now(); render(); };
el('go').onclick = send; el('done-ok').onclick = () => close_('home'); el('done-list').onclick = () => close_('list');
el('done-add').onclick = () => close_('new');
el('to-new').onclick = el('list-add').onclick = () => go_('new'); el('to-list').onclick = () => go_('list'); el('back').onclick = () => go_('home');
addEventListener('pointerdown', () => { K.touch = Date.now(); });
connect();
(async () => {
  while (!K.cfg) {
    try {
      const c = await api('/api/config'), ids = (v) => (v || []).filter((x) => x !== 'HOME');
      if (!['MOCK', 'SIM'].includes(c.run_mode)) {
        el('home-new').textContent = 'MOCK 또는 SIM에서만 사용할 수 있습니다.';
        return;
      }
      el('mode').textContent = `직원용 · ${c.run_mode}`;
      K.key = `moveit.kiosk.${c.run_mode}`; K.cfg = { pickups: ids(c.pickups), dropoffs: ids(c.dropoffs) };
      if (K.cfg.dropoffs.length && K.cfg.dropoffs.every((id) => /^G\d+$/.test(id))) {
        el('drop-label').textContent = '전달 탑승구';
      }
      try { K.intent = JSON.parse(sessionStorage.getItem(K.key) || 'null'); } catch { K.intent = null; }
      if (K.intent) { K.pick = K.intent.pickup; K.drop = K.intent.dropoff; K.msg = '등록됐는지 확인하지 못한 운반이 있습니다. 버튼을 눌러 확인해 주세요. 두 번 등록되지 않습니다.'; K.view = 'new'; }
      render();
    } catch { await new Promise((ok) => setTimeout(ok, 2000)); }
  }
})();
