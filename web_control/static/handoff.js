// MOVEIT 현장 인계 화면 (/handoff, 갤럭시 S24 가로)
// 표시는 모두 A 상태(a_state)에서 나온다. 버튼 판정은 PC 화면과 같은 common.js judgeHandoff (센서 필수).
// 새 인계 버튼과 재전송 버튼을 동시에 두지 않는다. 웹이 직접 주행을 재개하지 않는다.

const H = { snap: null, last: null, ws: false, submitting: false, awaitingState: false, retrying: false, events: [], phaseKey: null, sock: null, lastMsg: 0, recSince: null, recSawSlot: false,
  resume: null };   // 재출발 요청: { attempt, state: 'sending'|'accepted'|'unknown'|'conflict'|'invalid' }
const kindKo = (k) => (k === 'PICKUP' ? '적재' : '하역');
const now = () => new Date().toISOString();

// 이 단말 기준 기록 (연결·도착). 서버 기록(인계·주문)과 합쳐 최근 기록에 보여 준다.
function note(text, tag, cls = 'info', err = '') {
  H.events.unshift({ t: now(), text, tag, cls, err });
  H.events = H.events.slice(0, 30);
}

// ------------------------------------------------------------------ 연결
// 서버는 바뀐 것이 없어도 2초마다 상태를 다시 보낸다. 6초 동안 아무것도 못 받으면 (와이파이가 조용히 끊겨
// 연결 종료 신호도 안 오는 경우) 끊김으로 보고 잠근 뒤 다시 연결한다 — '연결됨'인 채 옛 안내를 보여 주지 않도록.
const STALE_MS = 6000;
function disconnected() {
  H.sock = null;
  H.ws = false;
  if (H.snap) return render();
  $$('conn').textContent = '연결 끊김';
  $$('where').className = 'where bad';
  $$('where').textContent = '연결 끊김';
  $$('say').textContent = '다시 연결하고 있어요';
  $$('sub').textContent = '와이파이를 확인해 주세요. 연결되면 첫 상태를 받아옵니다.';
}
function connect() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  H.sock = ws;
  H.lastMsg = Date.now();  // 첫 상태를 기다리는 연결도 6초 뒤에 다시 시도한다.
  ws.onclose = () => {
    if (H.sock !== ws) return;                              // 이미 버린 연결
    if (H.ws) note('이 단말 연결 끊김', '끊김', 'bad', '와이파이 또는 웹 서버 확인');
    disconnected(); setTimeout(connect, 2000);     // 끊기면 즉시 잠금
  };
  ws.onmessage = (e) => {
    if (H.sock !== ws || !receiveFrame(H, JSON.parse(e.data))) return;
    if (!H.ws) { H.ws = true; note(H.events.length ? '이 단말 다시 연결' : '이 단말 연결', H.events.length ? '재연결' : '연결됨'); }
    render();                                               // 새 상태를 받은 뒤에만 연결로 표시
  };
}
setInterval(() => {
  if (!H.sock || Date.now() - H.lastMsg <= STALE_MS) return;
  note('이 단말 응답 끊김 (6초 동안 소식 없음)', '끊김', 'bad', '와이파이 또는 웹 서버 확인');
  const old = H.sock; disconnected();
  try { old?.close(); } catch { /* 이미 닫힘 */ }
  setTimeout(connect, 500);
}, 1000);

// ------------------------------------------------------------------ 그리기
const $$ = (id) => document.getElementById(id);
function tileHtml(t, flags) {
  const v = { detected: ['', '감지됨'], empty: ['', '비어 있음'], unknown: ['?', '확인 필요'] }[t.state];
  const tag = flags.includes('wrong') ? '확인 필요' : flags.includes('target') ? '대상 칸' : '';
  return `<div class="slot ${t.state} ${flags}"><div class="n">${t.n}번 칸${tag ? `<span>${tag}</span>` : ''}</div>
    <div class="v"><span class="ic" aria-hidden="true">${v[0]}</span>${v[1]}</div>
    <div class="i">${t.job ? `주문 #${esc(shortJob(t.job))}` : t.pending ? `주문 #${esc(shortJob(t.pending))} (적재 예정)` : '배정 없음'}</div></div>`;
}

// 현재 인계 중에는 추가 주문의 후보 순서를 따르지 않는다. 칸 번호도 확정된 배정만 표시한다.
function nextTask(a, j, handoffs) {
  if (planNotice(a)) return { planning: true, failed: planFailed(a) };
  const id = upcoming(a)[0];
  const steps = a.steps || [];
  const stop = steps.find(st => st.step_id === id && st.status === 'pending');
  let here = j.step?.waypoint_id || a.robot?.at;
  if (!here && j.phase === 'dispatching') {
    // SIM은 위치 이름이 없다. 같은 미션에서 마지막으로 인계 완료된 지점과 비교한다.
    const last = handoffs.find(h => h.mission_id === a.mission_id && h.status === 'ACCEPTED');
    here = steps.find(st => st.step_id === last?.step_id && st.status === 'completed')?.waypoint_id;
  }
  return { stop, same: !!stop && stop.waypoint_id === here };
}

function view(j, a) {
  const wp = j.goal?.waypoint_id, t = j.target, kind = j.kind;
  const job = shortJob(j.step?.job_id);
  const steps = a.steps || [];
  const lastStep = j.step && steps.filter((x) => x.status !== 'completed' && x.step_id !== j.step.step_id).length === 0;
  const V = { where: ['', ''], say: '', sub: '', btn: null, note: '', nc: '', dim: false, mark: {} };
  const otherJob = j.tiles?.find((x) => x.job && x.n !== t);

  if (!H.ws) return { ...V, where: ['bad', '연결 끊김'], say: '연결이<br>끊겼습니다', sub: '와이파이를 확인해 주세요. 다시 연결되면 최신 상태를 받아옵니다.',
    btn: ['locked', '연결 대기 중'], note: '마지막으로 받은 상태입니다.', nc: 'bad', dim: true };
  if (j.phase === 'offline') return { ...V, where: ['bad', 'A 응답 없음'], say: '잠시<br>기다려 주세요', sub: '로봇 관리 서버(A)가 응답하지 않습니다. 관제 담당자에게 알려 주세요.',
    btn: ['locked', 'A 응답 대기'], note: '가방은 그대로 두세요.', nc: 'bad', dim: true };
  if (a.control_hold) return { ...V, where: ['bad', '관제 정지'],
    say: a.control_hold.confirmed ? '운행이<br>멈췄습니다' : '정지를<br>확인하고 있어요',
    sub: '짐을 그대로 두고 관제 담당자의 안내를 기다려 주세요.', nc: 'bad',
    btn: ['locked', '운행 중지'] };
  const R = j.resume;
  if (R) {   // 가방 이탈로 멈춘 주행 (SIM): 재적재 확인 및 출발 — 일반 인계 버튼과 동시에 켜지 않는다
    const at = R.wp ? `${esc(R.wp)} 이동 중 정지 · ` : '';
    const lost = R.slots.map((n) => `${n}번`).join('·');
    const mark = Object.fromEntries(R.slots.map((n) => [n, 'wrong']));
    const st = H.resume && H.resume.attempt === R.attempt ? H.resume.state : null;
    if (st === 'sending') return { ...V, where: ['warn', `${at}재출발 요청`], mark, say: '재출발을<br>요청하고 있어요',
      sub: '결과를 확인하는 중입니다. 다시 누르지 않아도 됩니다.', btn: ['busy', '<span class="spin"></span>확인 중'], nc: 'warn', note: '' };
    if (st === 'accepted') return { ...V, where: ['move', `${at}재출발 승인됨`], say: '재출발이<br>승인되었습니다',
      sub: '로봇이 다시 출발합니다. 실제 이동은 A 상태로 안내합니다.', note: '로봇이 움직이는 동안 가방을 넣거나 꺼내지 마세요.' };
    if (st === 'unknown') return { ...V, where: ['warn', `${at}결과 확인 중`], mark, say: '재출발 결과를<br>확인하고 있어요',
      sub: '응답을 받지 못했어요. 상태를 다시 읽은 뒤 안내합니다. 자동으로 다시 보내지 않습니다.', btn: ['locked', '결과 확인 중'], nc: 'warn', note: '' };
    // A ready 는 D 조회 후 2초 안에만 참이다(PR #33). 조회 사이 잠깐 거짓이 돼도 화면이 뒤집히지 않게 틀은 유지하고 버튼만 잠근다
    // 이 시도에서 한 번이라도 ready 였으면, 거짓이 된 순간부터 5초 동안은 틀을 유지한다 (409 뒤에도 같음)
    if (H.readyFor?.attempt !== R.attempt) H.readyFor = { attempt: R.attempt, seen: false, falseSince: null };
    if (R.ready) { H.readyFor.seen = true; H.readyFor.falseSince = null; }
    else if (H.readyFor.seen && H.readyFor.falseSince === null) {
      H.readyFor.falseSince = Date.now();
      setTimeout(render, 5100);   // 5초가 지나도 거짓이면 그때 일반 안내로 바꾼다 (상태 변화가 없어도 다시 그림)
    }
    const recent = !R.ready && R.restored && H.readyFor.seen && Date.now() - H.readyFor.falseSince < 5000;
    if (recent) return { ...V, where: ['warn', `${at}재적재 확인`], say: '가방을 다시<br>넣으셨나요?',
      sub: '실제 가방과 주문표, 주변 안전을 확인한 뒤 누르세요.', btn: ['locked', '재적재 확인 및 출발'],
      note: '출발 조건을 다시 확인하는 중입니다. 곧 다시 켜집니다.', nc: '' };
    if (!R.ready) return { ...V, where: ['bad', `${at}가방 이탈`], mark,
      say: R.restored ? '재출발 조건을<br>확인하고 있어요' : `<b>${lost} 칸</b> 가방이<br>빠졌습니다`,
      sub: R.restored ? '가방은 제자리에 있어요. 로봇 정지 확인이 끝나면 버튼이 켜집니다.'
        : '로봇이 완전히 멈춘 것을 확인한 뒤 원래 칸에 가방을 다시 넣어 주세요.',
      btn: ['locked', R.restored ? '재출발 조건 확인 중' : '가방을 다시 넣어 주세요'],
      note: st === 'conflict' ? '조건이 바뀌어 이전 요청은 취소했습니다. 상태를 다시 확인해 주세요.' : '원래 칸에 넣기만 해서는 출발하지 않습니다.', nc: st === 'conflict' ? 'warn' : '' };
    return { ...V, where: ['warn', `${at}재적재 확인`], mark: {}, say: '가방을 다시<br>넣으셨나요?',
      sub: '실제 가방과 주문표, 주변 안전을 확인한 뒤 누르세요.',
      btn: [R.canResume ? '' : 'locked', '재적재 확인 및 출발'], resume: R.canResume ? R.attempt : null,
      note: st === 'pending' ? '누른 순간 출발 조건을 다시 확인하는 중이었습니다. 버튼이 켜져 있을 때 다시 눌러 주세요.'
        : st === 'conflict' ? '조건이 바뀌어 이전 요청은 취소했습니다. 다시 확인한 뒤 누르세요.'
        : st === 'invalid' ? '요청 형식 오류입니다. 관제 담당자에게 알려 주세요.' : '누르면 로봇이 다시 출발합니다.', nc: st ? 'warn' : '' };
  }
  const rk = j.rk || { kind: 'generic', since: null };
  if (j.phase === 'recovery' && rk.kind === 'slot') {
    const bad = j.tiles.find((x) => x.differs) || j.tiles.find((x) => x.occ === null);
    if (bad) return { ...V, where: ['bad', `${wp ? `${esc(wp)} · ` : ''}주행 정지 · 칸 확인`], mark: { [bad.n]: 'wrong' },
      say: bad.occ === null ? `<b>${bad.n}번 칸</b>을<br>확인해 주세요` : bad.job ? `<b>${bad.n}번 칸</b> 가방을<br>다시 넣어 주세요` : `<b>${bad.n}번 칸</b>에 감지된 것을<br>꺼내 주세요`,
      sub: bad.occ === null ? '센서 신호를 받지 못해 A가 주행을 멈췄어요.'
        : bad.job ? '적재함 상태가 배정과 달라 A가 주행을 멈췄어요. 로봇이 멈춘 것을 확인한 뒤 되돌려 주세요.'
        : '비어 있어야 할 칸에서 무언가 감지돼 A가 주행을 멈췄어요(가방·손·물건 등). 로봇이 멈춘 것을 확인한 뒤 비워 주세요.',
      btn: ['locked', '복구 확인 중'], note: '되돌려도 풀리지 않으면 관제 담당자에게 알려 주세요.', nc: 'bad' };
  }
  if (j.phase === 'recovery') {
    const at = wp ? `${esc(wp)} · ` : '';
    const keep = hasBags(a) ? ' 가방은 그대로 두세요.' : '';
    // 칸 경보로 멈췄고 칸은 되돌아왔지만 A가 안 풀어 줌 — 기다려도 풀리지 않는다 (A에 푸는 절차 없음, 12/09 SIM-C2)
    if (rk.kind === 'slot_cleared' || (rk.kind === 'generic' && H.recSawSlot)) return { ...V, where: ['bad', `${at}주행 정지 · 칸 정상`],
      say: '관제 담당자에게<br>알려 주세요', sub: '칸은 원래대로 돌아왔지만 A가 아직 주행 정지를 풀지 않았어요. 웹에서는 다시 출발시킬 수 없습니다.',
      btn: ['locked', '관제 확인 대기'], note: '다시 안내할 때까지 칸에 가방을 넣거나 꺼내지 마세요.', nc: 'bad' };
    // A 재시작으로 운행 기록·위치를 잃음 (#56) — 저절로 풀리지 않음, 인계 잠금
    if (rk.kind === 'restart') return { ...V, where: ['bad', '운행 멈춤 · 로봇 위치 미확인'], say: '관제 담당자에게<br>알려 주세요',
      sub: `로봇 시스템이 다시 시작돼 이전 운행 기록과 로봇 위치를 잃었어요. 확인 전까지 적재·하역을 할 수 없어요.${keep}`,
      btn: ['locked', '관제 확인 대기'], note: '기다려도 저절로 풀리지 않습니다. 관제 담당자가 정리하면 이 화면이 바뀝니다.', nc: 'bad' };
    // 모든 인계 뒤 HOME 복귀 중 정지 (주행 실패 등) — 현장에서 할 일 없음
    if (rk.kind === 'home') return { ...V, where: ['bad', 'HOME 복귀 정지'], say: 'HOME 복귀가<br>멈췄습니다',
      sub: '모든 가방은 전달했어요. 관제 담당자에게 알려 주세요.', btn: ['locked', '관제 확인 대기'], note: '이 화면에서 할 일은 없습니다.', nc: 'bad' };
    // 그 밖(A 재시작 뒤 도착 조회 등)은 보통 몇 초 안에 풀린다. 오래 가면 관제 확인으로 바꾼다
    const since = Math.min(H.recSince ?? Date.now(), rk.since ?? Infinity);
    if (Date.now() - since >= RECOVERY_SLOW_MS) return { ...V, where: ['bad', `${at}복구 지연`], say: '관제 담당자에게<br>알려 주세요',
      sub: `A가 주행을 멈춘 채 복구가 끝나지 않았어요. 웹에서는 다시 출발시킬 수 없습니다.${keep}`,
      btn: ['locked', '관제 확인 대기'], note: '풀리면 이 화면이 자동으로 바뀝니다.', nc: 'bad', dim: true };
    return { ...V, where: ['warn', `${at}복구 확인 중`], say: '잠시<br>기다려 주세요', sub: `A가 로봇의 도착 기록을 확인하고 있어요.${keep}`,
      btn: ['locked', '복구 확인 중'], note: '보통 몇 초 안에 끝납니다.', nc: 'warn', dim: true };
  }
  if (j.phase === 'idle' || j.phase === 'completed') {
    const done = j.phase === 'completed';
    const where = ['warn', `${done ? '운행 종료' : '대기 중'} · 적재함 확인`];
    const unknown = j.tiles?.find(tile => tile.occ === null);
    if (unknown) return { ...V, where, say: `${unknown.n}번 칸 센서를<br>확인해 주세요`,
      sub: '센서 신호를 받지 못했어요. 관제 담당자에게 알려 주세요.', nc: 'warn' };
    const left = j.tiles?.filter(tile => tile.occ).map(tile => tile.n);
    if (left?.length) return { ...V, where, say: `${left.join('·')}번 칸을<br>비워 주세요`,
      sub: a.auto_dispatch ? '운행을 시작하려면 두 칸이 모두 비어 있어야 합니다.' : '비우면 무적재 이동이 열립니다.', nc: 'warn' };
    if (done) return { ...V, where: ['', '운행 종료'], say: '모든 인계가<br>끝났습니다', sub: '로봇이 HOME에 도착했습니다.' };
  }
  if (motionUnconfirmed(a)) return { ...V, where: ['warn', `${esc(wp)} · 실행 미승인`],
    say: KO.motion_unknown, sub: '관제 담당자에게 알려 주세요. 확인 전까지 가방을 그대로 두세요.' };
  // 출발 전 · 이동 중 · 다음 목표 준비 중: 적재함이 배정과 다르면 A가 출발을 막는다 → 무엇을 해야 하는지 먼저 안내
  if (['not_run', 'moving', 'dispatching'].includes(j.phase)) {
    const b = a.bag_slots, bad = j.tiles?.find((x) => x.mismatch), unknown = j.tiles?.find((x) => x.occ === null);
    const at = wp ? `${esc(wp)} ` : '';
    const moveNote = j.phase === 'not_run' ? '' : '로봇이 움직이는 동안 가방을 넣거나 꺼내지 마세요.';
    if (b && (b.alarm || b.dispatch_ready === false) && bad) {
      const moving = j.phase === 'moving';   // 이미 보낸 이동은 계속된다 (A는 진행 중 목표를 취소하지 않음)
      return { ...V, where: ['bad', moving ? `${esc(toWp(wp))} 이동 중 · 칸 확인` : `${at}출발 대기 · 칸 확인`], mark: { [bad.n]: 'wrong' },
        say: moving ? (bad.job ? `<b>${bad.n}번 칸</b> 가방이<br>빠졌습니다` : `<b>${bad.n}번 칸</b>에서 무언가<br>감지됐습니다`)
          : bad.job ? `<b>${bad.n}번 칸</b> 가방을<br>다시 넣어 주세요` : `<b>${bad.n}번 칸</b>에 감지된 것을<br>꺼내 주세요`,
        sub: moving ? `로봇이 도착해 멈추면 ${bad.n}번 칸을 ${bad.job ? '다시 채워' : '비워'} 주세요. 되돌리기 전에는 인계할 수 없습니다.`
          : '적재함 상태가 배정과 다릅니다. 되돌려야 출발할 수 있습니다.',
        note: moveNote, nc: 'bad' };
    }
    if (b && b.dispatch_ready === false && unknown) {
      return { ...V, where: ['warn', `${at}출발 대기 · 센서 확인`], mark: { [unknown.n]: 'wrong' },
        say: `<b>${unknown.n}번 칸</b>을<br>확인해 주세요`, sub: '센서 신호를 받지 못했어요. 관제 담당자에게 알려 주세요.',
        note: '센서가 확인되면 출발할 수 있습니다.', nc: 'warn' };
    }
  }
  if (j.next.failed && ['not_run', 'dispatching'].includes(j.phase))
    return { ...V, where: ['warn', '출발 대기'], say: '방문 순서<br>확인 중', sub: '관제 담당자에게 알려 주세요. 가방은 그대로 두세요.' };
  if (j.phase === 'idle' || j.phase === 'not_run') return { ...V, where: ['move', j.phase === 'idle' ? '대기 중' : '출발 대기'],
    say: j.phase === 'idle' ? '진행 중인<br>주문이 없습니다' : a.auto_dispatch ? '수거지로 출발을<br>준비하고 있어요' : '관제에서 실행하면<br>출발합니다', sub: '로봇이 도착하면 이 화면에서 안내합니다.' };
  if (j.phase === 'returning') return { ...V, where: ['move', '모든 인계 완료'], say: 'HOME 복귀 중', sub: '모든 가방을 전달했습니다. 이 화면에서 할 일이 없습니다.', note: 'HOME에 도착하면 운행이 끝납니다.' };

  if (j.phase === 'moving' || j.phase === 'dispatching') {
    if (j.phase === 'dispatching' && j.next.same) return { ...V, where: ['move', '같은 지점 · 다음 인계 준비 중'],
      say: lastDone(H.snap) || '다음 인계 준비 중', sub: '다음 주문 번호와 칸이 표시될 때까지 기다려 주세요.' };
    if (j.phase === 'dispatching') return { ...V, where: ['move', '다음 지점 준비 중'],
      say: lastDone(H.snap) || (steps.some((x) => x.status === 'completed') ? '확인되었습니다' : '곧 출발합니다'),
      sub: '곧 다음 지점으로 출발합니다. 로봇이 움직이는 동안 가방을 넣거나 꺼내지 마세요.', note: 'HOME에 도착하면 운행이 끝납니다.' };
    return { ...V, where: ['move', kind === '적재' ? '짐 수거하러 가는 중' : '짐 전달하러 가는 중'], say: `${esc(toWp(wp))} 이동 중`,
      sub: `도착하면 ${kind === '적재' ? '넣을' : '꺼낼'} 칸을 안내합니다. 로봇이 움직이는 동안 가방을 넣거나 꺼내지 마세요.`, note: `${lastDone(H.snap) ? `${lastDone(H.snap)} · ` : ''}도착 후 인계할 수 있습니다.` };
  }

  // ---- 도착 (인계 대기)
  const base = { ...V, where: ['', `${esc(wp)} 도착`], mark: t ? { [t]: 'target' } : {} };
  const pickSub = `수하물 표의 주문 번호 ${esc(eulReul(`#${job}`))} 확인해 주세요.`;
  const dropSub = otherJob ? `꺼낸 가방을 수령인에게 전달해 주세요. ${otherJob.n}번 칸은 다른 주문입니다.` : '꺼낸 가방을 수령인에게 전달해 주세요.';
  const next = j.next;
  const after = a.run_authorized === false ? '인계 후 출발하려면 관제 재승인이 필요합니다.'
    : next.failed ? '인계 후 관제에서 방문 순서를 확인할 때까지 기다려 주세요.'
    : next.planning ? '인계 후 새 방문 순서를 확인해 주세요.'
    : next.same ? '확인 후 같은 지점에서 다음 주문을 안내합니다.'
    : j.step.kind === 'PICKUP' || !lastStep ? '확인하면 다음 지점으로 출발합니다.' : '확인하면 HOME으로 복귀합니다.';

  if (j.requiresRun) return { ...base, say: '관제 재승인을<br>기다려 주세요',
    sub: j.openEvent ? '승인 후 같은 요청을 자동으로 다시 보냅니다.' : '승인 후 인계를 확인해 주세요.',
    btn: ['locked', '관제 재승인 대기'], nc: 'warn' };
  if (j.openEvent) {
    if (j.openEvent.status === 'RECOVERY_PENDING') return { ...base, where: ['warn', `${esc(wp)} · 복구 확인 중`], say: '잠시<br>기다려 주세요',
      sub: '확인 요청을 보관하고 있어요. 복구가 끝나면 같은 요청을 자동으로 보냅니다.', btn: ['locked', '복구 대기 중'], nc: 'warn', note: '다시 누르지 않아도 됩니다.' };
    if (j.openEvent.status === 'PENDING_SEND' || H.retrying) return { ...base, say: sayAsk(j, t), sub: j.step.kind === 'PICKUP' ? pickSub : dropSub,
      btn: ['busy', '<span class="spin"></span>확인 중'], note: 'A의 응답을 기다리는 중입니다. 다시 누르지 않아도 됩니다.' };
    return { ...base, where: ['warn', `${esc(wp)} 도착 · 응답 확인`], say: '확인 요청의<br>결과를 모릅니다', sub: '같은 요청을 다시 보내도 한 번만 처리됩니다.',
      btn: ['retry', '같은 요청 다시 보내기'], retry: j.openEvent.event_id, note: '새로 확인하지 말고 이 버튼만 눌러 주세요.', nc: 'warn' };
  }
  if (!j.tiles) return { ...base, where: ['warn', `${esc(wp)} 도착`], say: '센서가<br>연동되지 않았습니다', sub: a.auto_dispatch ? '관제 담당자에게 센서 연결을 확인해 달라고 알려 주세요.' : `관제 PC에서 ${kind}을 확인해 주세요.`,
    btn: ['locked', '센서 미연동'], note: '이 단말은 적재함 센서가 있어야 사용할 수 있습니다.', nc: 'warn' };
  if (a.bag_slots.alarm) {
    if (j.latched) {   // 이동 중 생긴 경보가 남음: 대상 칸도 배정대로 한 번 되돌려야 풀린다
      const fix = j.tiles.find((x) => x.differs) || j.tiles[t - 1];
      const pick = j.step.kind === 'PICKUP';
      return { ...base, where: ['bad', `${esc(wp)} 도착 · 칸 확인`], mark: { ...base.mark, [fix.n]: 'wrong' },
        say: fix.n === t ? (pick ? `<b>${t}번 칸</b>을 비웠다가<br>다시 넣어 주세요` : `<b>${t}번 칸</b>에 가방을<br>다시 넣었다가 꺼내 주세요`)
          : fix.job ? `<b>${fix.n}번 칸</b> 가방을<br>다시 넣어 주세요` : `<b>${fix.n}번 칸</b>에 감지된 것을<br>꺼내 주세요`,
        sub: `이동 중에 칸 상태가 바뀌어 경보가 남아 있어요. ${j.tiles.filter((x) => x.differs).length > 1 ? '두 칸을' : `${fix.n}번 칸을`} 배정대로 한 번 되돌리면 풀립니다.`,
        btn: ['locked', `${fix.n}번 칸을 원래대로 하면 켜집니다`], note: '되돌린 뒤 안내에 따라 다시 넣거나 꺼내 주세요.', nc: 'bad' };
    }
    const bad = j.tiles.find((x) => x.mismatch) || j.tiles.find((x) => x.n !== t);
    // 적재 대상 칸은 비었는데 빈(배정 없는) 다른 칸에 들어감 = 칸을 착각해 넣은 경우 → 대상 칸으로 옮기라고 안내
    const moved = j.step.kind === 'PICKUP' && t && j.tiles[t - 1]?.occ === false && !bad.job && bad.occ === true;
    if (moved) return { ...base, where: ['bad', `${esc(wp)} 도착 · 칸 확인`], mark: { ...base.mark, [bad.n]: 'wrong' },
      say: `가방은 <b>${t}번 칸</b>에<br>넣어 주세요`, sub: `${bad.n}번 칸에 넣으셨다면 ${t}번 칸으로 옮겨 주세요.`,
      btn: ['locked', `${t}번 칸으로 옮기면 켜집니다`], note: `${t}번 칸에 감지되고 ${bad.n}번 칸이 비면 버튼이 켜집니다.`, nc: 'bad' };
    return { ...base, where: ['bad', `${esc(wp)} 도착 · 칸 확인`], mark: { ...base.mark, [bad.n]: 'wrong' },
      say: bad.job ? `<b>${bad.n}번 칸</b> 가방을<br>다시 넣어 주세요` : `<b>${bad.n}번 칸</b>에 감지된 것을<br>꺼내 주세요`,
      sub: `${kind} 대상은 ${t ? `${t}번 칸` : '다른 칸'}입니다.${bad.job ? ` ${bad.n}번 칸은 다른 주문입니다.` : ''}`,
      btn: ['locked', bad.job ? `${bad.n}번 칸에 다시 넣으면 켜집니다` : `${bad.n}번 칸을 비우면 켜집니다`],
      note: bad.job ? `${bad.n}번 칸 가방을 다시 넣으면 ${t ? `${t}번 칸 ` : ''}${eulReul(kind)} 확인할 수 있어요.`
        : `${bad.n}번 칸은 비어 있어야 해요. 비우면 ${t ? `${t}번 칸 ` : ''}${eulReul(kind)} 확인할 수 있어요.`, nc: 'bad' };
  }
  if (!t) return { ...base, where: ['bad', `${esc(wp)} 도착 · 칸 없음`], say: j.step.kind === 'PICKUP' ? '비어 있는 칸이<br>없습니다' : '이 주문이 든 칸을<br>찾지 못했습니다',
    sub: '관제 담당자에게 알려 주세요.', btn: ['locked', `${kind} 불가`], nc: 'bad' };
  const unknown = j.tiles.find((x) => x.occ === null);
  if (unknown) return { ...base, where: ['warn', `${esc(wp)} 도착 · 센서 확인`], say: `<b>${unknown.n}번 칸</b>을<br>확인해 주세요`,
    sub: '센서 신호를 받지 못했어요. 관제 담당자에게 알려 주세요.', btn: ['locked', '센서 확인 대기'], note: `${unknown.n}번 칸 센서가 다시 잡히면 버튼이 켜집니다.`, nc: 'warn' };
  if (notObserved(j, a)) return { ...base, where: ['warn', `${esc(wp)} 도착 · 센서 확인 중`], say: '잠시<br>기다려 주세요',
    sub: '도착 뒤 두 칸 상태를 아직 받지 못했어요. 확인되면 할 일을 안내합니다.', btn: ['locked', '센서 확인 중'], note: '가방은 그대로 두세요.', nc: 'warn' };
  if (a.auto_dispatch && j.block) return { ...base, where: ['warn', `${esc(wp)} 도착 · 인계 보류`],
    say: '인계 상태를<br>확인해 주세요', sub: esc(j.block), btn: ['locked', '인계 보류'], nc: 'warn' };
  const rejected = j.last?.status === 'REJECTED'
    ? `직전 확인이 거부됨${j.last.last_error ? `: ${esc(reasonKo(j.last.last_error))}` : ' — 센서가 맞을 때 버튼이 켜지면 다시 눌러 주세요.'}` : '';
  if (H.submitting || H.awaitingState) return { ...base, say: sayAsk(j, t), sub: j.step.kind === 'PICKUP' ? pickSub : dropSub,
    btn: ['busy', '<span class="spin"></span>확인 중'], note: 'A의 응답을 기다리는 중입니다. 다시 누르지 않아도 됩니다.' };
  if (j.waitSensor) return { ...base, say: j.step.kind === 'PICKUP' ? `<b>${t}번 칸</b>에<br>가방을 넣어 주세요` : `<b>${t}번 칸</b>에서<br>가방을 꺼내 주세요`,
    sub: j.step.kind === 'PICKUP' ? pickSub : dropSub, btn: ['locked', j.step.kind === 'PICKUP' ? '가방을 넣으면 켜집니다' : '가방을 꺼내면 켜집니다'],
    note: rejected || `${t}번 칸 센서가 ${j.step.kind === 'PICKUP' ? '감지하면' : '비었음을 확인하면'} 버튼이 켜집니다.`, nc: rejected ? 'bad' : '' };
  const confirmDrop = needsDropoffConfirmation(j);
  return { ...base, say: confirmDrop ? `<b>${t}번 칸</b>이<br>비었습니다` : sayAsk(j, t),
    sub: confirmDrop ? '수령인이 가방을 받으면 <strong>짐 인수 확인</strong>을 눌러 주세요.' : j.step.kind === 'PICKUP' ? pickSub : dropSub,
    btn: [j.canConfirm ? '' : 'locked', `${t}번 칸 ${j.step.kind === 'PICKUP' ? '적재' : '짐 인수'} 확인`], handoff: j.canConfirm ? j.step.step_id : null,
    note: rejected || (otherJob && j.step.kind === 'DROPOFF' ? `${otherJob.n}번 칸 가방은 그대로 두세요.` : after), nc: rejected ? 'bad' : '' };
}
const sayAsk = (j, t) => (j.step.kind === 'PICKUP' ? `<b>${t}번 칸</b>에<br>실으셨나요?` : `<b>${t}번 칸</b>에서<br>꺼내셨나요?`);

function cargoEmpty(a) {   // 적재를 마쳤는데 하역 안 한 주문이 없고, 칸 배정·센서에 짐이 없음 (센서 값 모름이면 비었다고 보지 않음)
  const st = a.steps || [], done = (job, kind) => st.some((x) => x.job_id === job && x.kind === kind && x.status === 'completed');
  if (st.some((x) => x.kind === 'PICKUP' && done(x.job_id, 'PICKUP') && !done(x.job_id, 'DROPOFF'))) return false;
  const b = a.bag_slots;
  return !b || (!(b.jobs || []).some((x) => x) && !(b.occupied || []).some((x) => x !== false));
}
function render() {
  const s = H.snap; if (!s) return;
  if (s.a_connected) H.last = s.a_state || {};
  const a = s.a_connected ? (s.a_state || {}) : (H.last || {});
  const j = judgeHandoff({ ...s, a_state: a }, { wsConnected: H.ws, submitting: H.submitting || H.awaitingState, requireSensors: true });
  if (!s.a_connected && H.ws) j.phase = 'offline';
  j.rk = j.phase === 'recovery' ? recoveryKind({ ...s, a_state: a }) : null;
  if (j.phase === 'recovery') { H.recSince ??= Date.now(); if (j.rk?.kind === 'slot') H.recSawSlot = true; }
  else if (j.phase !== 'offline' && H.ws) { H.recSince = null; H.recSawSlot = false; }
  j.resume = j.phase === 'offline' || !H.ws ? null
    : judgeResume({ ...s, a_state: a }, { wsConnected: H.ws, submitting: H.resume?.state === 'sending' });
  // 시도가 바뀌거나 복구가 끝나면 이전 재출발 요청은 끝난 것
  if (H.resume && (!j.resume || j.resume.attempt !== H.resume.attempt) && H.resume.state !== 'sending') H.resume = null;
  j.next = nextTask(a, j, s.handoffs || []);
  let v = view(j, a);
  // '확인 중'이 10초 넘게 이어지면(A·웹 서버 응답 지연) 기다리라는 말 대신 서버 확인이 필요하다고 알린다. 버튼은 계속 잠겨 있고, 결과가 오면 원래 안내로 돌아간다
  const busy = v.btn?.[0] === 'busy' ? `${j.step?.step_id}|${j.goal?.attempt_id}` : null;
  if (busy !== H.busy?.key) H.busy = busy ? { key: busy, since: Date.now() } : null;
  if (H.busy && Date.now() - H.busy.since >= RECOVERY_SLOW_MS) v = { ...v, btn: ['locked', '서버 확인이 필요합니다'], note: '응답이 늦어지고 있어요. 다시 누르지 않아도 됩니다.', nc: 'warn' };
  renderUnloadingAlert(j, true);

  const route = j.route;
  // 연결이 끊겼거나 A가 멈춰 주문을 확인할 수 없을 때는 '주문 없음'이라고 단정하지 않는다 (모두 끝난 것을 확인한 경우만 없음)
  const unsure = ['offline', 'recovery'].includes(j.phase) && !((a.steps || []).length && a.steps.every((x) => x.status === 'completed'));
  $$('order').innerHTML = j.step
    ? `<span>주문 #${esc(shortJob(j.step.job_id))}</span><span class="route">${esc(route?.pickup || '미확인')} → ${esc(route?.dropoff || '미확인')}</span>`
    : `<span style="opacity:.7">${j.phase === 'dispatching' ? '다음 주문 준비 중'
      : j.phase === 'not_run' ? `주문 ${new Set((a.steps || []).map((x) => x.job_id)).size}건 · ${a.auto_dispatch ? '배차 준비 중' : '관제 실행 전'}` : unsure ? '주문 상태 미확인' : '진행 중인 주문 없음'}</span>`;
  $$('conn').className = `conn ${H.ws && s.a_connected ? '' : 'off'}`;
  $$('conn').textContent = !H.ws ? '연결 끊김' : s.a_connected ? '연결됨' : 'A 응답 없음';

  $$('where').className = `where ${v.where[0]}`; $$('where').innerHTML = v.where[1];
  $$('say').innerHTML = v.say; $$('sub').innerHTML = v.sub;
  $$('slot-summary').textContent = !H.ws || !s.a_connected ? '마지막 수신' : slotSummary(j.tiles);
  $$('slots').innerHTML = j.tiles
    ? j.tiles.map((t) => tileHtml(t, `${v.mark[t.n] || ''} ${v.dim ? 'dim' : ''}`)).join('')
    : '<div class="slot unknown" style="grid-column:1/-1"><div class="n">적재함 센서</div><div class="v"><span class="ic">?</span>미연동</div><div class="i">센서 정보 없음</div></div>';
  const b = $$('btn');
  b.classList.toggle('hide', !v.btn);
  if (v.btn) {
    b.className = `btn ${v.btn[0]}`; b.innerHTML = v.btn[1];
    b.disabled = !(v.handoff || v.retry || v.resume);
    b.onclick = v.handoff ? () => sendHandoff(a.mission_id, v.handoff) : v.retry ? () => retry(v.retry)
      : v.resume ? () => sendResume(a.mission_id, v.resume) : null;   // 이전 핸들러 교체
  } else { b.onclick = null; b.disabled = true; }
  $$('note').className = `note ${v.nc}`; $$('note').textContent = v.note;
  // 물류가 없거나 끝났고 적재함이 비었을 때만 이 화면에 무적재 이동 조작을 띄운다 (짐이 있거나 물류 운행 중이면 인계 화면)
  // 무적재 이동이 진행 중이면(취소 버튼이 필요) 센서가 잠깐 흔들려도 내리지 않는다
  const f = $$('navframe');
  let navBusy = false;
  try { navBusy = !!f.contentWindow?.navBusy; } catch { /* 아직 없음 */ }
  const navOk = !!(s.a_connected && H.ws && ['idle', 'not_run', 'completed'].includes(j.phase)
    && (navBusy || (!a.auto_dispatch && cargoEmpty(a))));
  if (navOk && !f.getAttribute('src')) f.src = '/navigate?embed=1';   // 미리 불러 두기만 (숨김) — 진행 중 이동 여부를 알기 위해
  // 메인은 인계 화면. 무적재 이동은 버튼을 눌러야 같은 화면 안에 펼친다 (새 창 없음)
  if (navBusy) H.navOpen = true;    // 이동 중(다른 기기 요청 포함)이면 펼쳐 둔다 — 결과·취소 버튼이 보여야 함
  if (!navOk) H.navOpen = false;    // 물류 시작·짐 감지·연결 끊김이면 인계 화면으로
  const show = navOk && !!H.navOpen;
  f.classList.toggle('hide', !show);
  document.body.classList.toggle('navmode', show);
  renderOrder(s, a, j, v);   // 화면 전환을 정한 뒤에 그린다 — 먼저 그리면 무적재 이동에서 돌아온 직후 주문 칸이 다음 상태가 올 때까지(약 2초) 안 보임
  document.querySelector('header .title').textContent = show ? '무적재 이동' : '수하물 운반';
  const go = $$('navgo');
  go.classList.toggle('hide', !navOk || show || !!v.btn);   // 인계 버튼이 있으면 그게 먼저
  go.onclick = () => { H.navOpen = true; render(); };
  // 돌아가기 버튼은 이동 조작 안(이동 요청 아래)에 있다 — 이동 중에는 그 자리에 '이동 취소'가 나오고 접히지 않는다
  window.navClose = () => { let busy = false; try { busy = !!f.contentWindow?.navBusy; } catch { /* 없음 */ } if (!busy) { H.navOpen = false; render(); } };
  if (!$$('log').classList.contains('hide')) renderLog(s, a, j);
}

// 요청 번호만 이 탭에 저장한다. 진행 상태는 현재 미션에서 매번 읽는다.
const PO = { cfg: null, pick: null, drop: null, intent: null, sending: false, msg: '', mc: '', key: '', ids: [] };
function renderTrip(a, j, live) {
  const next = $$('trip-next'), receipt = $$('my-order');
  next.textContent = '';
  receipt.replaceChildren();
  const steps = a.steps || [];
  if (live && !j.requiresRun && !j.openEvent && a.ready !== false) {
    const { stop, same, planning } = j.next;
    if (j.next.failed) {
      next.textContent = '다음 목적지 미확정 · 관제 확인 필요';
    } else if (planning && a.run_authorized) {
      next.textContent = j.step ? '다음 목적지는 이번 인계 후 확정돼요.' : '다음 방문 순서를 계산하고 있어요.';
    } else if (stop && (a.run_authorized || j.phase === 'not_run')) {
      const slot = j.tiles?.find(tile => tile.job === stop.job_id);
      const first = !j.step && !steps.some(st => st.status === 'completed');
      const label = first ? '첫 목적지' : same ? '다음 · 같은 지점' : '다음';
      const action = stop.kind === 'PICKUP' ? '수거' : '전달';
      next.textContent = `${label}　${stop.waypoint_id} · ${action} #${shortJob(stop.job_id)}${slot ? ` · ${slot.n}번 칸` : ''}`;
    } else if (j.step?.kind === 'DROPOFF' && a.run_authorized && steps.every(st =>
        st.status === 'completed' || st.step_id === j.step.step_id)) {
      next.textContent = '다음　HOME 복귀';
    }
    for (const id of PO.ids) {
      const own = steps.filter(st => st.job_id === id);
      const pick = own.find(st => st.kind === 'PICKUP'), drop = own.find(st => st.kind === 'DROPOFF');
      if (!pick || !drop) continue;
      const state = drop.status === 'completed' ? '전달 완료'
        : drop.status === 'waiting_confirmation' ? '인수 대기'
        : drop.status === 'executing' ? '전달 중'
        : pick.status === 'completed' ? '적재 완료'
        : pick.status === 'waiting_confirmation' ? '적재 대기'
        : pick.status === 'executing' ? '수거 중'
        : a.control_hold ? '관제 정지' : a.run_authorized ? '수거 대기' : a.auto_dispatch ? '배차 준비 중' : '승인 대기';
      const row = document.createElement('div');
      row.textContent = `내 요청 #${shortJob(id)}　${pick.waypoint_id} → ${drop.waypoint_id} · ${state}`;
      receipt.append(row);
    }
  }
  next.classList.toggle('hide', !next.textContent);
  receipt.classList.toggle('hide', !receipt.childElementCount);
}
function renderOrder(s, a, j, v) {
  const box = $$('porder');
  const live = H.ws && s.a_connected && !a.recovery_required && !motionUnconfirmed(a)
    && !document.body.classList.contains('navmode');
  const moving = j.phase === 'moving' && a.run_authorized && v.where[0] === 'move';
  const idle = ['idle', 'not_run'].includes(j.phase) && ['대기 중', '출발 대기'].includes(v.where[1]);
  const show = !!(PO.cfg && live && (idle || moving));
  if (!show || (moving && !PO.wasMoving)) PO.open = false;
  PO.wasMoving = moving;
  PO.enabled = show;
  const open = show && !!(PO.open || PO.intent || PO.sending);
  renderTrip(a, j, live && !open && !['bad', 'warn'].includes(v.where[0]));
  document.body.classList.toggle('choosing', open);
  document.body.classList.toggle('travelling', !!moving);
  box.classList.toggle('hide', !show);
  $$('po-approval').textContent = a.auto_dispatch ? '접수 후 수거지로 자동 출발합니다.' : '출발은 관제 PC에서 승인합니다.';
  $$('po-approval').classList.toggle('hide', !show || !!moving);
  if (!show) return;
  const n = new Set((a.steps || []).map((x) => x.job_id)).size;
  if (idle) {
    $$('where').textContent = n ? `주문 ${n}건 · ${a.auto_dispatch ? '배차 준비 중' : '출발 승인 대기'}` : '운반 요청';
    $$('say').textContent = open || n ? '' : '짐을 어디로 보낼까요?';
    $$('sub').textContent = open || n ? '' : '짐을 맡길 곳과 받을 곳을 선택해 주세요.';
  } else if (open) {
    $$('where').textContent = `${j.goal.waypoint_id} 이동 중 · 추가 요청`;
    $$('say').textContent = $$('sub').textContent = '';
  }
  const here = !moving && a.robot?.at && !a.robot.moving_to ? a.robot.at : null;
  $$('po-lbl').textContent = here ? '로봇 위치' : '로봇';
  $$('po-here').textContent = here || '위치 미확인';
  $$('po-here').className = here ? '' : 'unk';
  $$('po-here').parentElement.classList.toggle('hide', !!moving);
  $$('po-detail').classList.toggle('hide', !open);
  const trigger = $$('po-open');
  trigger.classList.toggle('hide', open);
  trigger.textContent = n ? '+ 짐 운반 추가 요청' : '짐 운반 요청하기';
  trigger.disabled = !!orderBlock(a, true);
  trigger.classList.toggle('locked', trigger.disabled);
  trigger.onclick = () => {
    PO.pick = PO.cfg.pickups.includes(here) ? here : null;
    PO.drop = null;
    PO.open = true; PO.msg = ''; render();
  };
  $$('po-close').classList.toggle('hide', !!PO.intent || PO.sending);
  $$('po-close').onclick = () => { PO.open = false; render(); };
  // 응답을 모르는 주문은 이미 A 에 들어가 한도(4건)를 채웠을 수 있다 → '같은 요청 확인'은 한도로 막지 않는다 (같은 ID 라 늘어나지 않음)
  const block = (PO.intent ? null : orderBlock(a, s.a_connected)) || (PO.pick && PO.pick === PO.drop && !PO.intent ? '수거 지점과 전달 지점이 같아요. 다른 지점을 골라 주세요.' : null);
  const lockPick = !!orderBlock(a, s.a_connected) || PO.sending || !!PO.intent;   // 응답 모르는 주문이 있으면 지점을 바꾸지 않는다
  const chips = (el, ids, cur, set) => {
    // 방송이 버튼을 누른 순간과 뗀 순간 사이에 도착해도 같은 버튼에서 터치를 마친다.
    if (!el.childElementCount) {
      for (const id of ids) {
        const button = document.createElement('button');
        button.className = 'chip2';
        button.dataset.id = button.textContent = id;
        button.onclick = () => { set(id); PO.msg = ''; render(); };
        el.append(button);
      }
    }
    for (const button of el.children) {
      const chosen = button.dataset.id === cur;
      button.classList.toggle('on', chosen);
      button.setAttribute('aria-pressed', String(chosen));
      button.disabled = lockPick;
    }
  };
  chips($$('po-pick'), PO.cfg.pickups, PO.pick, (id) => { PO.pick = id; });
  chips($$('po-drop'), PO.cfg.dropoffs, PO.drop, (id) => { PO.drop = id; });
  const repeated = PO.pick && PO.drop && (a.jobs || []).some(job => {
    const route = jobRoute(H.snap, job.job_id);
    return job.status !== 'completed' && route?.pickup === PO.pick && route.dropoff === PO.drop;
  });
  const btn = $$('po-btn');
  btn.disabled = !!block || PO.sending || !PO.pick || !PO.drop;
  btn.className = `btn pobtn ${btn.disabled ? 'locked' : ''}`;
  btn.textContent = PO.sending ? '요청 중' : PO.intent ? '같은 요청 확인'
    : !PO.pick ? '짐을 맡길 곳을 선택하세요' : !PO.drop ? '받을 곳을 선택하세요'
    : `${PO.pick} → ${PO.drop} ${repeated ? '별도 짐 추가' : '운반 요청'}`;
  btn.onclick = sendOrder;
  const m = $$('po-msg');
  m.className = `pomsg ${block ? 'bad' : PO.mc}`; m.textContent = block || PO.msg;
  m.classList.toggle('hide', !block && PO.mc === 'ok' && (!!$$('my-order').childElementCount || !n));
}
async function sendOrder() {
  if (!PO.enabled || PO.sending || $$('po-btn').disabled || $$('po-detail').classList.contains('hide')) return;
  PO.sending = true;
  const again = !!PO.intent;   // '같은 요청 확인'
  try {
    if (!PO.intent) {
      const id = Array.from(crypto.getRandomValues(new Uint8Array(16)), (x) => x.toString(16).padStart(2, '0')).join('');
      PO.intent = { intent_id: id, pickup: PO.pick, dropoff: PO.drop, origin: 'phone' };
    }
    try { sessionStorage.setItem(PO.key, JSON.stringify(PO.intent)); } catch { /* 저장 못 해도 보낸다 */ }
    render();
    let r = await api('/api/job-requests', { method: 'POST', body: JSON.stringify(PO.intent) });
    // 같은 고유값이면 E는 기존 기록을 돌려준다. 그 기록의 결과를 아직 모르면 같은 ID로 A에 다시 묻는다 (PC 재전송 버튼과 같은 경로)
    if (again && r?.request_id === `req-${PO.intent.intent_id}` && OPEN.includes(r.status) && r.status !== 'RECOVERY_PENDING')
      r = await api(`/api/job-requests/${encodeURIComponent(r.request_id)}/retry`, { method: 'POST' });
    if (r?.request_id !== `req-${PO.intent.intent_id}` || !r.job_id || !KO[r.status]) throw new Error('접수 기록을 확인할 수 없습니다. 같은 요청 확인을 눌러 주세요.');
    if (OPEN.includes(r.status)) {   // E가 기록했지만 A 결과를 모름 → 같은 고유값을 유지 (새 주문으로 다시 만들지 않음)
      PO.msg = `주문 #${shortJob(r.job_id)} ${KO[r.status]} — 같은 요청 확인을 눌러 주세요 (두 번 등록되지 않습니다).`; PO.mc = 'bad';
      return;
    }
    note(`주문 ${KO[r.status]} ${PO.intent.pickup} → ${PO.intent.dropoff} (#${shortJob(r.job_id)})`, '주문', r.status === 'ACCEPTED' ? 'info' : 'warn');
    PO.msg = r.status === 'ACCEPTED' ? `주문 #${shortJob(r.job_id)} 등록됨 · ${PO.intent.pickup} → ${PO.intent.dropoff}` : `주문 #${shortJob(r.job_id)}: ${KO[r.status]}${r.reason ? ` (${reasonKo(r.reason)})` : ''}`;
    PO.mc = r.status === 'ACCEPTED' ? 'ok' : 'bad';
    if (r.status === 'ACCEPTED') {
      PO.open = false;
      PO.ids = [r.job_id, ...PO.ids.filter(id => id !== r.job_id)].slice(0, 12);
      try { sessionStorage.setItem(PO.key + '.jobs', JSON.stringify(PO.ids)); } catch { /* 탭 메모리 유지 */ }
    }
    PO.intent = null; try { sessionStorage.removeItem(PO.key); } catch { /* 무시 */ }
  } catch (err) {
    if (err.status === 422 || err.status === 409) { PO.intent = null; try { sessionStorage.removeItem(PO.key); } catch { /* 무시 */ } }
    PO.msg = err.status === 422 || err.status === 409 ? `등록 안 됨: ${reasonKo(err.message)}` : '응답을 받지 못했어요. 같은 요청 확인을 눌러 주세요 (두 번 등록되지 않습니다).';
    PO.mc = 'bad';
  } finally { PO.sending = false; await refresh(H).catch(() => {}); render(); }
}

// ------------------------------------------------------------------ 인계 / 재전송
async function sendHandoff(missionId, stepId) {
  if (H.submitting) return;
  H.submitting = true; render();                 // 누른 즉시 잠금
  try { await api('/api/handoffs', { method: 'POST', body: JSON.stringify({ mission_id: missionId, step_id: stepId }) }); }
  catch { /* 결과는 기록과 새 A 상태로 확인한다 */ }
  finally { H.awaitingState = !(await refresh(H)); H.submitting = false; render(); }   // 기록과 대조한 뒤 잠금 해제
}
// 재적재 확인 및 출발: 누른 순간의 두 ID를 고정하고 한 번만 보낸다. 자동 재전송 없음 (요청서 §5)
async function sendResume(missionId, attemptId) {
  if (H.resume?.state === 'sending') return;
  H.resume = { attempt: attemptId, state: 'sending' }; render();   // 중복 터치 즉시 잠금
  let state = 'unknown', code = 0;
  try {
    const r = await fetch('/api/mission/resume', { method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ mission_id: missionId, attempt_id: attemptId }) });
    code = r.status;
    const body = await r.json().catch(() => ({}));
    // 409 중 A가 '조건 확인 중'(recovery_pending)으로 거절한 것은 시도가 바뀐 것과 구분한다 — 버튼이 다시 켜지면 직원이 다시 누른다
    const pending = /pending|stop evidence/i.test(String(body.detail || ''));
    state = r.ok && body.outcome === 'accepted' ? 'accepted' : code === 409 ? (pending ? 'pending' : 'conflict') : code === 422 ? 'invalid' : 'unknown';
  } catch { state = 'unknown'; }                                    // 응답 유실·연결 끊김
  note(`재적재 확인 및 출발${code ? ` (${code})` : ''}`, { accepted: '승인', conflict: '조건 변경', pending: '조건 확인 중', invalid: '형식 오류', unknown: '결과 미확인' }[state],
    state === 'accepted' ? 'ok' : state === 'unknown' ? 'warn' : 'bad');
  H.resume = { attempt: attemptId, state };
  await refresh(H); render();
  if (state === 'unknown') await confirmAfterUnknown(attemptId);
}
// 결과를 모르면 상태를 다시 읽을 수 있을 때까지 잠근다. 같은 시도가 여전히 승인 가능하면 직원이 다시 확인할 수 있다
async function confirmAfterUnknown(attemptId) {
  for (let i = 0; i < 60 && H.resume?.attempt === attemptId && H.resume.state === 'unknown'; i++) {
    if (await refresh(H) && H.ws && H.snap.a_connected && H.resume?.attempt === attemptId && H.resume.state === 'unknown') {
      H.resume = { attempt: attemptId, state: 'checked' };
      break;
    }
    await new Promise((ok) => setTimeout(ok, 1500));
  }
  render();
}

async function retry(eventId) {
  if (H.retrying) return;
  H.retrying = true; render();
  try { await api(`/api/handoffs/${encodeURIComponent(eventId)}/retry`, { method: 'POST' }); } catch { /* 기록으로 확인 */ }
  finally { await refresh(H); H.retrying = false; render(); }
}

// ------------------------------------------------------------------ 최근 기록 (읽기 전용, 이 미션)
function renderLog(s, a, j) {
  const mid = a.mission_id;
  const hs = (s.handoffs || []).filter((h) => h.mission_id === mid);
  const jobs = new Set((a.jobs || []).map((x) => x.job_id));
  const rs = (s.job_requests || []).filter((r) => r.job_id && jobs.has(r.job_id) || (r.mission_id === mid && OPEN.includes(r.status)));
  const open = hs.filter((h) => OPEN.includes(h.status)).length + rs.filter((r) => OPEN.includes(r.status)).length;
  const tagOf = (st) => ({ ACCEPTED: ['ok', '수락'], REJECTED: ['bad', '거부'], CONFLICT: ['bad', '충돌'], UNCONFIRMED: ['warn', '응답 미확인'],
    RECOVERY_PENDING: ['warn', '복구 대기'], PENDING_SEND: ['warn', '전송 중'] }[st] || ['info', st]);
  const where = (stepId) => {
    const st = (a.steps || []).find((x) => x.step_id === stepId);
    return st ? `${st.waypoint_id} · ${kindKo(st.kind)} 확인 (#${shortJob(st.job_id)})` : stepId;
  };
  const rows = [
    ...hs.map((h) => { const [c, tag] = tagOf(h.status);
      const err = [h.attempts > 1 ? `${h.attempts}회 보냄` : '', h.last_error || (h.status === 'REJECTED' ? 'A가 사유를 주지 않음' : '')].filter(Boolean).join(' · ');
      return { t: h.updated_at, text: where(h.step_id), tag, cls: c, err, ec: c === 'warn' ? 'warn' : '' }; }),
    ...rs.map((r) => { const [c, tag] = tagOf(r.status);
      return { t: r.updated_at, text: `주문 접수 ${r.pickup} → ${r.dropoff}${r.job_id ? ` (#${shortJob(r.job_id)})` : ''}`, tag, cls: c, err: reasonKo(r.last_error || r.reason || ''), ec: c === 'warn' ? 'warn' : '' }; }),
    ...H.events.map((e) => ({ ...e, ec: e.cls === 'bad' ? '' : 'warn' })),
    // 운행 기록 (서버): 경고·정지·복구·도착 — 이 미션 것만
    ...(s.events || []).filter((e) => !mid || e.mission_id === mid || !e.mission_id).map((e) => ({ t: e.t, text: e.text,
      tag: { ok: '해제', info: '안내', warn: '경고', bad: '정지' }[e.level] || e.level, cls: e.level, err: '', ec: '' })),
  ].sort((x, y) => String(y.t).localeCompare(String(x.t))).slice(0, 20);
  $$('log-order').textContent = j.step ? `주문 #${shortJob(j.step.job_id)} · ${j.route?.pickup} → ${j.route?.dropoff}` : '';
  const side = [['연결', !H.ws ? '연결 끊김' : s.a_connected ? '연결됨' : 'A 응답 없음', H.ws && s.a_connected ? 'ok' : 'bad'],
    ['A 상태', KO[a.recovery_required ? 'recovery_required' : a.mission_status] || '-', a.recovery_required ? 'warn' : ''],
    ['적재함 센서', slotSummary(j.tiles), ''], ['결과 미확인 요청', open ? `${open}건` : '없음', open ? 'warn' : 'ok']];
  $$('log-side').innerHTML = side.map(([k, v, c]) => `<div><div class="k">${k}</div><div class="v ${c}">${esc(v)}</div></div>`).join('');
  $$('log-rows').innerHTML = rows.map((r) => `<li><span class="t">${hms(r.t)}</span><span class="w">${esc(r.text)}</span>
    <span class="tag ${r.cls}">${esc(r.tag)}</span>${r.err ? `<span class="e ${r.ec}">${esc(r.err)}</span>` : ''}</li>`).join('')
    || '<li><span></span><span class="w" style="color:var(--muted)">기록 없음</span></li>';
}
$$('logbtn').onclick = () => { $$('log').classList.remove('hide'); render(); };
$$('log-close').onclick = () => { $$('log').classList.add('hide'); };

connect();

// MOCK 에서 센서 자동 변경이 꺼져 있으면(가방 넣기/꺼내기를 사람이 흉내) 머리줄에 센서 페이지 바로가기
(async () => {
  try {
    const cfg = await (await fetch('/api/config')).json();
    const pickups = (cfg.pickups || []).filter((id) => id !== 'HOME'), dropoffs = (cfg.dropoffs || []).filter((id) => id !== 'HOME');
    $$('phone-mode').textContent = cfg.run_mode;
    if (pickups.length && dropoffs.length) {
      PO.cfg = { pickups, dropoffs }; PO.key = `moveit.phoneOrder.${cfg.run_mode}`;
      try { PO.intent = JSON.parse(sessionStorage.getItem(PO.key) || 'null'); } catch { PO.intent = null; }
      try {
        const ids = JSON.parse(sessionStorage.getItem(PO.key + '.jobs'));
        if (Array.isArray(ids)) PO.ids = ids.filter(id => typeof id === 'string').slice(0, 12);
      } catch { /* 번호가 없으면 전체 운행 상태만 표시 */ }
      PO.pick = PO.intent?.pickup; PO.drop = PO.intent?.dropoff;
      if (PO.intent) { PO.msg = '응답을 받지 못한 주문이 있어요. 같은 요청 확인을 눌러 주세요.'; PO.mc = 'bad'; }
      render();
    }
    if (cfg.run_mode !== 'MOCK') return;
    const r = await fetch('/api/mock/sensors', { method: 'POST', headers: { 'content-type': 'application/json' }, body: '{}' });
    const j = await r.json();
    if (r.ok && j.auto === false) document.getElementById('mocksens').classList.remove('hide');
  } catch { /* 없으면 표시 안 함 */ }
})();
