// MOVEIT 웹 공통 (PC 관제 / 현장 인계 화면이 같이 쓴다)
// 화면에 보이는 미션·주문·단계·적재함 상태는 모두 A가 준 값(a_state)이다. E는 요청과 발신 기록만 관리한다.

const $ = (s) => document.querySelector(s);
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
const hms = (iso) => { if (!iso) return ''; const d = new Date(iso), p = (n) => String(n).padStart(2, '0'); return `${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`; };

// A 상태 값은 A 코드(mission_manager) 그대로 소문자로 온다. E 기록 상태는 대문자.
const KO = {
  pending: '대기', executing: '이동 중', waiting_confirmation: '인계 대기', completed: '완료',
  run_on: '승인됨', run_off: '실행 요청 전', run_unapproved: '실행 미승인',
  hold_pending: '정지 확인 중', hold_confirmed: '관제 정지 중',
  motion_unknown: '주행 상태 확인 필요', job_active: '처리 중',
  idle: '대기', active: '운행 중', returning_home: 'HOME 복귀 중', recovery_required: '복구 확인 중',
  applied: '계획 적용', deferred: '인계 후 재계획', rejected: '계획 거부', timeout: '계획 시간 초과', failed: '계획 실패',
  PENDING_SEND: '전송 중', UNCONFIRMED: '응답 미확인', RECOVERY_PENDING: 'A 복구 대기', ACCEPTED: '수락', REJECTED: '거부', CONFLICT: '충돌',
};
// 지점 이름 뒤 조사 '로/으로' (G8로, G6으로, HOME으로). 숫자는 읽는 소리 기준: 0·3·6 → 으로, 1(일)·7(칠)·8(팔) → 로
function toWp(w) {
  const c = String(w ?? '').slice(-1);
  if (/[0-9]/.test(c)) return `${w}${'036'.includes(c) ? '으로' : '로'}`;
  const code = c.charCodeAt(0) - 0xac00;
  if (code >= 0 && code < 11172) { const jong = code % 28; return `${w}${jong === 0 || jong === 8 ? '로' : '으로'}`; }
  return `${w}${/[LlRr]$/.test(c) ? '로' : '으로'}`;
}
// A가 돌려준 거부 사유(영문, web_gateway.py)를 현장 문구로. 모르는 사유는 원문 그대로
const REASON_KO = [
  ['owner_busy', '다른 작업(무적재 이동 등)이 기체를 쓰고 있어 실행할 수 없습니다. 그 작업이 끝난 뒤 다시 누르세요.'],
  ['mission is returning home or complete', '이번 운행은 끝났습니다(HOME 복귀 중 또는 완료). 새 주문은 다음 운행에서 접수됩니다.'],
  ['at most eight pending steps', '대기 중인 주문이 너무 많습니다(최대 4건). 일부를 처리한 뒤 다시 등록하세요.'],
  ['mission_id differs', '운행 정보가 바뀌었습니다. 화면을 새로고침한 뒤 다시 시도하세요.'],
  ['external step reconciliation required', 'A가 복구 확인 중이라 받을 수 없습니다. 복구가 끝나면 다시 시도하세요.'],
  ['two distinct waypoints', '수거와 전달 위치가 같거나 등록되지 않은 지점입니다.'],
  ['already registered with different waypoints', '같은 주문 번호가 다른 구간으로 이미 등록되어 있습니다.'],
  // 미션 실행 요청 (web_gateway.py run)
  ['mission is complete or empty', '실행할 주문이 없거나 이미 끝난 운행입니다.'],
  ['check both bag sensors before dispatch', '출발 전에 적재함 두 칸의 센서 상태를 확인해 주세요.'],
  ['already authorized', '이미 실행이 승인된 운행입니다.'],
  ['C or D service is unavailable', '경로 계산(C) 또는 주행(D)이 준비되지 않았습니다.'],
  ['waiting for an approved plan', '방문 순서 계획을 기다리는 중입니다. 잠시 뒤 다시 눌러 주세요.'],
  ['last confirmed waypoint unavailable', '마지막 확인 위치를 알 수 없어 재계획할 수 없습니다. 관제 담당자에게 알려 주세요.'],
];
function reasonKo(reason) {
  if (!reason) return '';
  const hit = REASON_KO.find(([en]) => String(reason).includes(en));
  return hit ? hit[1] : String(reason);
}
// 추가 접수 때 현재 구간은 유지하고 새 순서가 확정되기 전까지 이전 계획은 그리지 않는다.
const planFailed = a => ['failed', 'rejected', 'timeout'].includes(a.plan_status);
function planNotice(a) {
  if (a.plan_status === 'deferred') return '이번 인계 후 순서 확정';
  if (a.plan_status === 'pending') return '방문 순서 계산 중';
  if (planFailed(a)) return '다음 순서 미확정 · 계획 확인 필요';
  return '';
}
function upcoming(a) {
  if (planNotice(a)) return [];
  const done = new Set((a.steps || []).filter(x => x.status === 'completed').map(x => x.step_id));
  return (a.order || []).filter(id => id !== a.current_goal?.step_id && !done.has(id));
}

// 주문 등록을 미리 막아야 하는 이유 (A가 거부할 것이 확실한 경우만). null 이면 등록 가능
const MAX_PENDING_STEPS = 8;   // A web_gateway.py 와 같은 값
function orderBlock(a, aConnected) {
  if (!aConnected) return 'A가 응답하지 않아 주문을 받을 수 없습니다.';
  if (a.recovery_required) return 'A가 복구 확인 중이라 주문을 받을 수 없습니다.';
  if (a.mission_status === 'returning_home') return '이번 운행이 HOME으로 복귀 중입니다. 도착하면 새 운행으로 주문을 받습니다.';
  if (a.mission_status === 'completed') return (a.bag_slots?.occupied || []).some((o) => o !== false)
    ? '이번 운행은 끝났습니다. 적재함을 비우면 새 운행으로 주문을 받습니다.'
    : '이번 운행은 끝났습니다. 새 운행이 열리면 바로 주문을 받습니다.';
  const waiting = (a.steps || []).filter((x) => x.status === 'pending').length;
  if (waiting + 2 > MAX_PENDING_STEPS) return '대기 중인 주문이 최대(4건)입니다. 일부를 처리한 뒤 등록하세요.';
  return null;
}
// 주문 번호 짧게: JOB-56AD1BF7 → 1BF7 (휴대폰·PC·수하물 표 공통 표기)
const shortJob = (id) => (id ? String(id).replace(/^JOB-/, '').slice(-4).toUpperCase() : '');
// 목적격 조사 을/를 (주문 번호 끝 글자 읽는 소리 기준: 0영·1일·3삼·6육·7칠·8팔 → 을, 영문자 L·M·N·R → 을)
function eulReul(w) {
  const c = String(w ?? '').slice(-1);
  if (/[0-9]/.test(c)) return `${w}${'013678'.includes(c) ? '을' : '를'}`;
  const code = c.charCodeAt(0) - 0xac00;
  if (code >= 0 && code < 11172) return `${w}${code % 28 ? '을' : '를'}`;
  return `${w}${/[LMNRlmnr]/.test(c) ? '을' : '를'}`;
}
const badge = (s) => `<span class="st st-${esc(s)}">${esc(KO[s] || s)}</span>`;
const OPEN = ['PENDING_SEND', 'UNCONFIRMED', 'RECOVERY_PENDING'];

// 송신 전 실패와 송신 후 승인 해제 모두 목표가 남을 수 있다. 도착 후에는 인계 상태를 따른다.
const motionUnconfirmed = (a) => !!a.current_goal && a.run_authorized === false
  && !a.waiting_confirmation && !a.recovery_required;

async function api(path, opts = {}) {
  const r = await fetch(path, { headers: { 'Content-Type': 'application/json' }, ...opts });
  const body = await r.json().catch(() => ({}));
  if (!r.ok) throw Object.assign(new Error(typeof body.detail === 'string' ? body.detail : r.statusText), { status: r.status });
  return body;
}

// HTTP 조회보다 먼저 읽은 방송이 늦게 도착해도 완료된 인계를 다시 열지 않는다.
// 조회 번호는 같은 연결 안에서만 비교한다. 재연결 뒤 첫 방송보다 HTTP 조회가 앞설 수 있다.
function receiveFrame(screen, frame) {
  if (screen.snapSocket === screen.sock && frame.read_id < screen.snap?.read_id) return false;
  screen.snapSocket = screen.sock;
  screen.snap = frame;
  screen.lastMsg = Date.now();
  screen.awaitingState = false;
  return true;
}

async function refresh(screen) {
  const previous = screen.snap, socket = screen.sock;
  try {
    const current = await api('/api/state');
    if (screen.sock === socket && (screen.snap === previous || current.read_id > screen.snap?.read_id)) {
      screen.snapSocket = socket;
      screen.snap = current;
    }
  } catch { /* 다음 방송을 기다린다 */ }
  return screen.snap !== previous;
}

// 주문 구간: E 작업 요청 기록(미션이 바뀌어도 남음)을 먼저 보고, 없으면 A 단계에서 찾는다.
function jobRoute(snap, jobId) {
  const r = (snap?.job_requests || []).find((x) => x.job_id === jobId);
  if (r) return { pickup: r.pickup, dropoff: r.dropoff };
  const st = (snap?.a_state?.steps || []).filter((x) => x.job_id === jobId);
  const p = st.find((x) => x.kind === 'PICKUP'), d = st.find((x) => x.kind === 'DROPOFF');
  return p || d ? { pickup: p?.waypoint_id, dropoff: d?.waypoint_id } : null;
}

// 적재함 2칸 (A bag_slots, 선택 필드). 없으면 null = 센서 미사용/미연동.
// 배열 첫 값이 1번 칸. occupied: true 감지, false 비어 있음, null 미확인. jobs: 인계가 확정된 주문 ID (null 미배정).
function slotTiles(a) {
  const b = a?.bag_slots;
  if (!b) return null;
  // 두 칸 모드에서 센서 배열이 누락돼도 수동 인계로 전환하지 않는다.
  const occupied = Array.isArray(b.occupied) && b.occupied.length === 2 ? b.occupied : [null, null];
  // 표시 전용: 지금 단계가 적재면 대상 칸에 넣을 주문 (A 배정은 인계 확정 뒤에 생김 — 판단에는 쓰지 않음)
  const cur = (a.steps || []).find((s) => s.step_id === a.current_goal?.step_id);
  const pendingJob = cur?.kind === 'PICKUP' ? cur.job_id : null;
  return occupied.map((value, i) => {
    const occ = typeof value === 'boolean' ? value : null;
    const job = (b.jobs || [])[i] ?? null;
    return {
      n: i + 1, job, occ: occ ?? null, target: b.target_slot === i + 1,
      pending: !job && b.target_slot === i + 1 ? pendingJob : null,
      state: occ === true ? 'detected' : occ === false ? 'empty' : 'unknown',
      differs: occ !== null && occ !== undefined && occ !== (job !== null),   // 배정과 다름 (대상 칸 포함)
      // A slot_status 와 같게: 인계 대기 중에만 대상 칸 변경을 허용. 이동 중에는 대상 칸도 배정과 같아야 한다
      mismatch: occ !== null && occ !== undefined && occ !== (job !== null) && !(a.waiting_confirmation && b.target_slot === i + 1),
    };
  });
}
// '감지 1/2'는 두 센서 값이 모두 알려진 경우에만
const slotSummary = (tiles) => tiles && tiles.every((t) => t.occ !== null)
  ? `감지 ${tiles.filter((t) => t.occ).length}/${tiles.length}` : tiles ? '확인 필요 칸 있음' : '센서 미사용';

// 주행 정지(recovery_required)의 종류 — 안내 문구를 고르기 위한 것. A 상태와 E 운행 기록(snap.events)만 본다.
//   bag: 가방 이탈 (bag_resume 있음, 재출발 버튼 경로)   slot: 칸 경보로 정지, 아직 칸이 배정과 다름
//   slot_cleared: 칸 경보로 정지했고 칸은 원래대로 돌아왔지만 A가 아직 안 풀어 줌 (A에 푸는 절차 없음 — 관제 확인 필요)
//   home: 모든 인계 뒤 HOME 복귀 중 정지   generic: 그 밖 (A 재시작 뒤 도착 조회 등 — 보통 몇 초 안에 풀림)
//   restart: A 재시작으로 운행 기록(주문·목표·위치)을 잃고 장부 점유만 남음 (#56 A1_MOCK 3절) — 저절로 풀리지 않음, 위치 미확인
// since: 정지가 시작된 시각(ms). 기록이 없으면 null
const RECOVERY_SLOW_MS = 10000;   // 이보다 오래 풀리지 않으면 '관제 담당자에게 알려 주세요'로 바꾼다
// #62 A 가 준 정지 원인 (recovery_reason). E 는 그대로 보이기만 하고 추측하지 않는다
const RECOVERY_REASON_KO = { restart: 'A 재시작', readiness_lost: '로봇 위치·준비 신호 끊김', result_timeout: '이동 결과 대기 시간 초과', review_required: '관제 검토 필요' };
function recoveryKind(snap) {
  const a = snap?.a_state || {};
  if (!a.recovery_required) return null;
  const ev = (snap.events || []).filter((e) => e.mission_id === a.mission_id);   // 최근 것이 앞
  const endIdx = ev.findIndex((e) => e.code === 'recovery_end');
  const start = ev.slice(0, endIdx < 0 ? ev.length : endIdx).find((e) => String(e.code).startsWith('recovery'));
  const since = start ? Date.parse(start.t) : null;
  const goal = a.current_goal || {};
  const tiles = slotTiles(a);
  if (a.bag_resume) return { kind: 'bag', since };
  if (a.bag_slots?.alarm && tiles?.some((t) => t.differs || t.occ === null)) return { kind: 'slot', since };
  if (start?.code === 'recovery_slot') return { kind: 'slot_cleared', since };
  // 재시작으로 기록을 잃은 경우만 'restart'. 실제 A 는 재시작해도 주문을 보존하므로 원인이 restart 라도 기록이 있으면 일반 안내 + 원인으로 보인다
  if (recordsLost(a)) return { kind: 'restart', since };
  const allHanded = (a.steps || []).length > 0 && a.steps.every((x) => x.status === 'completed');
  if ((goal.waypoint_id === 'HOME' && !goal.step_id) || allHanded) return { kind: 'home', since };
  return { kind: 'generic', since };
}
const recordsLost = (a) => !!a?.recovery_required && (!a.recovery_reason || a.recovery_reason === 'restart')
  && !(a.steps || []).length && !a.current_goal?.waypoint_id && !a.robot;
// 방금 A 가 수락한 인계: 'G1 전달 완료' / 'S1 적재 완료' (A 단계가 completed 인 것만, 없으면 '')
function lastDone(snap) {
  const a = snap?.a_state || {};
  for (const h of snap?.handoffs || []) {   // 최근 것이 앞
    if (h.mission_id !== a.mission_id || h.status !== 'ACCEPTED') continue;
    const st = (a.steps || []).find((x) => x.step_id === h.step_id);
    return st?.status === 'completed' ? `${st.waypoint_id} ${st.kind === 'DROPOFF' ? '전달' : '적재'} 완료` : '';
  }
  return '';
}
const hasBags = (a) => (a?.bag_slots?.jobs || []).some((x) => x);

// 가방 이탈 후 재출발 승인 (요청서 §5, PR #33, 공항 SIM 전용)
// A가 bag_resume 을 줄 때만 대상이다. null/없음이면 일반 복구 안내만 한다. 센서 복구·재접속·새로고침으로 자동 호출하지 않는다.
function judgeResume(snap, { wsConnected, submitting = false } = {}) {
  const a = snap?.a_state || {}, r = a.bag_resume;
  if (!r || !a.recovery_required) return null;
  const slots = (r.slots || []).map(Number);
  const tiles = slotTiles(a);
  const restored = !!tiles && slots.every((n) => tiles[n - 1]?.occ === true) && tiles.every((t) => !t.differs);
  const openEvent = (snap.handoffs || []).some((h) => h.mission_id === a.mission_id && OPEN.includes(h.status));
  const attempt = a.current_goal?.attempt_id || null;
  const canResume = !!wsConnected && !!snap.a_connected && a.source === 'SIM' && a.recovery_required === true
    && r.ready === true && !!a.mission_id && !!attempt && !submitting && !openEvent;
  return { slots, ready: r.ready === true, restored, canResume, attempt, mission: a.mission_id, wp: a.current_goal?.waypoint_id, openEvent };
}

// 인계 버튼 판정 — 두 화면이 같은 규칙을 쓴다 (개발 요청서 §3, A PR #32 slot_status: handoff_ready 가 참이어야 A가 수락)
// opts.requireSensors: 현장 단말은 센서가 없으면 잠근다. PC는 센서가 없으면 기존 수동 인계.
function judgeHandoff(snap, { wsConnected, submitting = false, requireSensors = false } = {}) {
  const a = snap?.a_state || {};
  const goal = a.current_goal;
  const step = goal?.step_id ? (a.steps || []).find((s) => s.step_id === goal.step_id) : null;
  const tiles = slotTiles(a), b = a.bag_slots;
  const route = step ? jobRoute(snap, step.job_id) : null;
  const last = step ? (snap?.handoffs || []).find((h) => h.mission_id === a.mission_id && h.step_id === step.step_id) : null;
  const openEvent = last && OPEN.includes(last.status) ? last : null;
  const kind = step?.kind === 'PICKUP' ? '적재' : step?.kind === 'DROPOFF' ? '하역' : null;
  const target = b?.target_slot ?? null;
  const v = { a, goal, step, route, kind, tiles, target, last, openEvent, canConfirm: false, block: null, phase: 'idle' };

  if (!wsConnected) return { ...v, phase: 'offline', block: '웹 서버와 연결이 끊겼습니다. 다시 연결되면 최신 상태를 받습니다.' };
  if (!snap?.a_connected) return { ...v, phase: 'offline', block: 'A(Mission Manager)가 응답하지 않습니다.' };
  if (a.recovery_required) return { ...v, phase: 'recovery', block: 'A가 주행을 멈추고 복구 확인 중입니다. 웹에서는 풀 수 없습니다.' };
  if (a.mission_status === 'completed') return { ...v, phase: 'completed' };
  // 인계 수락 직후 A가 다음 목표를 보내기 전에는 current_goal 이 잠깐 비어 있다 — 운행 중이면 '대기'가 아니다
  if (!goal && a.run_authorized && a.mission_status === 'returning_home') return { ...v, phase: 'returning' };
  if (!goal && a.run_authorized && a.mission_status === 'active') return { ...v, phase: 'dispatching' };
  if (!goal) return { ...v, phase: (a.steps || []).length && !a.run_authorized ? 'not_run' : 'idle' };
  if (!step) return { ...v, phase: 'returning' };
  if (!(a.waiting_confirmation && step.status === 'waiting_confirmation')) return { ...v, phase: 'moving' };

  v.phase = 'arrived';
  // A가 재시작 후 도착을 확인해도 새 인계는 관제 재승인이 필요하다. 기존 요청의 재전송과 구분한다.
  const reapproval = a.handoff_requires_run === true
    ? { ...v, requiresRun: true, block: '미션 실행 요청을 눌러 다시 승인해 주세요.' } : null;
  if (openEvent) {
    if (openEvent.status === 'RECOVERY_PENDING' && reapproval) return reapproval;
    return { ...v, block: openEvent.status === 'RECOVERY_PENDING' ? 'A 복구 뒤 같은 요청을 다시 보냅니다.' : '이전 요청의 결과를 확인하는 중입니다.' };
  }
  if (!tiles) {
    if (requireSensors || a.auto_dispatch) return { ...v, block: '적재함 센서가 연동되지 않았습니다.' };
    return reapproval || { ...v, canConfirm: !submitting };
  }
  if (b.alarm) {
    // A는 이동 중 바뀐 칸 경보를 두 칸이 배정과 정확히 같아질 때까지 유지한다 (44ecf8b). 대상 칸까지 포함해 되돌려야 풀린다
    const latched = !tiles.some((t) => t.mismatch);
    return { ...v, latched, block: latched
      ? `이동 중 칸 상태가 바뀌어 경보가 남아 있습니다. ${target ? (step.kind === 'PICKUP' ? `${target}번 칸을 비웠다가 다시 넣어 주세요.` : `${target}번 칸에 가방을 다시 넣었다가 꺼내 주세요.`) : '두 칸을 배정대로 되돌려 주세요.'}`
      : '대상이 아닌 칸의 상태가 바뀌었습니다. 칸을 확인해 주세요.' };
  }
  if (!target) return { ...v, block: step.kind === 'PICKUP' ? '비어 있는 칸이 없습니다.' : '이 주문이 든 칸을 찾지 못했습니다.' };
  const unknown = tiles.find((t) => t.occ === null);
  if (unknown) return { ...v, block: `${unknown.n}번 칸 센서 신호가 없습니다. 관제 담당자에게 알려 주세요.` };
  if (reapproval) return reapproval;
  if (a.auto_dispatch && (a.control_hold || a.ready !== true || a.run_authorized !== true))
    return { ...v, block: a.control_hold ? '관제 정지 중입니다.' : '운행 준비 상태를 확인하고 있습니다.' };
  if (notObserved(v, a) || b.handoff_ready !== true)
    return { ...v, waitSensor: true };
  if (a.auto_dispatch) {
    // 도착 뒤 제출할 주문, 칸 배정, 두 센서가 같은 인계를 가리켜야 한다.
    const pick = step.kind === 'PICKUP';
    const matches = kind && step.job_id && step.waypoint_id === goal.waypoint_id && b.alarm === false
      && [1, 2].includes(target) && Array.isArray(b.jobs) && b.jobs.length === 2
      && tiles.every(({ n, occ }, i) => {
        const job = b.jobs[i];
        if (n === target) return job === (pick ? null : step.job_id) && occ === pick;
        return job !== step.job_id && (job === null || (typeof job === 'string' && !!job)) && occ === (job !== null);
      });
    if (!matches) return { ...v, block: '주문과 적재함 상태가 일치하지 않습니다. 대상 칸을 확인해 주세요.' };
  }
  return { ...v, canConfirm: !submitting };
}

// 자동 배차는 도착 뒤 센서 표본을 받았다는 응답이 있어야 인계한다.
const notObserved = (j, a) => j?.phase === 'arrived' && !!a?.bag_slots
  && (a.auto_dispatch ? a.bag_slots.observed_after_arrival !== true : a.bag_slots.observed_after_arrival === false);

// 센서가 아는 것은 칸이 비었다는 사실뿐이다. 실제 인계는 직원이 확인한다.
function needsDropoffConfirmation(j) {
  const tile = j.tiles?.[j.target - 1];
  return j.canConfirm && j.step?.kind === 'DROPOFF' && tile?.occ === false &&
    tile.job === j.step.job_id && j.a.bag_slots.observed_after_arrival === true;
}

// 경과 시간과 단계는 A가 결정한다. 이전 목표나 복구 중인 화면에는 안내를 남기지 않는다.
function currentUnloadingAlert(j) {
  const { a, goal, step, target, tiles } = j;
  const alert = a.unloading_alert, slots = a.bag_slots;
  if (!alert || j.phase !== 'arrived' || !j.waitSensor || step.kind !== 'DROPOFF' ||
      a.ready !== true || a.run_authorized !== true || a.handoff_requires_run || a.bag_resume ||
      slots.observed_after_arrival !== true || slots.dispatch_ready !== true ||
      slots.handoff_ready !== false || ![1, 2].includes(target) ||
      tiles.length !== 2 || tiles.some(t => typeof t.occ !== 'boolean' || t.differs) ||
      !tiles[target - 1].occ || !step.job_id || tiles[target - 1].job !== step.job_id) return null;

  if (![alert.alert_id, alert.mission_id, alert.step_id, alert.attempt_id, alert.waypoint_id]
        .every(id => typeof id === 'string' && id.trim()) ||
      alert.mission_id !== a.mission_id || goal.mission_id !== a.mission_id ||
      alert.attempt_id !== goal.attempt_id ||
      alert.step_id !== step.step_id || alert.target_slot !== target ||
      alert.waypoint_id !== goal.waypoint_id || alert.waypoint_id !== step.waypoint_id ||
      !['staff', 'control'].includes(alert.level) ||
      !Number.isSafeInteger(alert.elapsed_sec) || alert.elapsed_sec < 0) return null;
  return alert;
}

function renderUnloadingAlert(j, staffScreen) {
  const el = document.getElementById('unloading-alert');
  const alert = currentUnloadingAlert(j);
  unloadingPopup(alert, staffScreen);
  if (!alert) {
    if (!el.hidden) {
      el.hidden = true;
      el.textContent = '';
      delete el.dataset.level;
      delete el.dataset.alertId;
    }
    return;
  }
  const slot = `${alert.target_slot}번 칸`;
  const support = alert.level === 'control';
  const text = staffScreen
    ? (support ? `${slot} 하역 지연 · 관제 지원 요청` : `${slot} 하역 재알림 · 이 칸만 비워 주세요`)
    : (support ? `${alert.waypoint_id} · ${slot} 하역 지연 — 관제 담당자는 현장 직원에게 확인해 주세요.`
               : `${alert.waypoint_id} · ${slot} 하역 대기 — 현장 직원에게 다시 안내 중입니다.`);
  // WebSocket 상태 갱신 때마다 같은 안내를 스크린 리더가 반복하지 않게 한다.
  if (el.dataset.alertId === alert.alert_id && el.dataset.level === alert.level && el.textContent === text) return;
  el.dataset.alertId = alert.alert_id;
  el.dataset.level = alert.level;
  el.hidden = false;
  el.textContent = text;
}
