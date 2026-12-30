// MOVEIT 수하물 관제 (E, PC 화면)
// 화면에 보이는 미션·주문·단계·적재함 상태는 모두 A가 준 값(a_state)이다. E는 요청과 발신 기록만 관리한다.
// 공통 함수·인계 판정은 common.js (현장 인계 화면과 같이 쓴다).

let S = { config: null, wps: {}, snap: null, lastA: null, lastAt: null, ws: false, orderBlocked: true,
  submitting: false, awaitingState: false, sock: null, lastMsg: 0, recSince: null };

function msg(text, ok, keepFault) {
  const m = $(S.lastA?.auto_dispatch ? '#dispatch-msg' : '#form-msg'); m.className = `small ${ok ? 'ok' : 'err'}`; m.textContent = text;
  if (!keepFault) document.querySelectorAll('[data-fault]').forEach((x) => x.classList.remove('armed')); // 결함은 다음 요청 1회에만 적용
}

// ------------------------------------------------------------------ 실시간
function setWs(on) {
  S.ws = on;
  $('#ws-badge').className = `dot ${on ? 'on' : 'off'}`;
  $('#ws-badge').textContent = on ? '웹 연결' : '웹 연결 끊김';
  if (!on && !S.snap) {
    $('#stale-banner').hidden = false;
    $('#stale-banner').textContent = '웹 연결이 끊겼습니다. 첫 상태를 받기 위해 다시 연결하고 있습니다.';
  }
  render();
}
// 서버는 2초마다 상태를 다시 보낸다. 6초 동안 못 받으면 (연결 종료 신호 없이 끊긴 경우) 끊김으로 보고 다시 연결한다.
const STALE_MS = 6000;
function connect() {
  const ws = new WebSocket(`${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws`);
  S.sock = ws;
  S.lastMsg = Date.now();  // 첫 상태를 기다리는 연결도 6초 뒤에 다시 시도한다.
  // 연결이 끊기면 즉시 끊김으로, 재접속 뒤 새 상태를 받은 다음에만 연결로 표시한다
  ws.onclose = () => { if (S.sock !== ws) return; S.sock = null; setWs(false); setTimeout(connect, 2000); };
  ws.onmessage = (e) => {
    if (S.sock !== ws || !receiveFrame(S, JSON.parse(e.data))) return;
    if (!S.ws) setWs(true); else render();
  };
}
setInterval(() => {
  if (!S.sock || Date.now() - S.lastMsg <= STALE_MS) return;
  const old = S.sock; S.sock = null; setWs(false);
  try { old?.close(); } catch { /* 이미 닫힘 */ }
  setTimeout(connect, 500);
}, 1000);

// 정지가 RECOVERY_SLOW_MS 넘게 이어지는지 (이 화면이 처음 본 시각과 운행 기록 시각 중 이른 것 기준)
function recoverySlow(rk) {
  S.recSince ??= Date.now();
  return Date.now() - Math.min(S.recSince, rk?.since ?? Infinity) >= RECOVERY_SLOW_MS;
}
const allDone = (a) => (a.steps || []).length > 0 && a.steps.every((x) => x.status === 'completed');
const wpOf = (a, stepId) => (a.steps || []).find((x) => x.step_id === stepId)?.waypoint_id;
// '다음 S4 적재 #81DF' — 같은 지점이 여러 번 나와도 주문 번호로 구분
function nextText(a, stepId) {
  const st = (a.steps || []).find((x) => x.step_id === stepId);
  return st ? `${esc(st.waypoint_id)} ${kindKo(st.kind)} <b>#${esc(shortJob(st.job_id))}</b>` : esc(stepId);
}
const kindKo = (k) => (k === 'PICKUP' ? '적재' : '하역');

function render() {
  const s = S.snap; if (!s || !S.config) return;
  // A가 응답하지 않으면 마지막으로 받은 상태를 흐리게 보여 준다 (화면이 갑자기 비지 않게)
  // 웹 연결이 끊기면 마지막으로 받은 값은 '현재'가 아니다 (PR #34) — A 연결도 미확인으로 본다
  const current = S.ws && s.a_connected;
  if (current && S.lastA?.mission_id && S.lastA.mission_id !== s.a_state?.mission_id) {
    $('#form-msg').textContent = '';
    $('#dispatch-msg').textContent = '';
  }
  if (current) { S.lastA = s.a_state || {}; S.lastAt = new Date(); }
  const stale = !current && !!S.lastA;
  const a = current ? (s.a_state || {}) : (S.lastA || {});
  const view = { ...s, a_state: a };
  $('#a-badge').className = `dot ${current ? 'on' : 'off'}`;
  $('#a-badge').textContent = current ? '배차 연결' : S.ws ? '배차 응답 없음' : '배차 연결 미확인';
  $('#where').textContent = location.host;
  $('#grid').classList.toggle('stale', stale);
  const sb = $('#stale-banner');
  sb.hidden = current;
  sb.textContent = !S.ws ? '웹 연결이 끊겼습니다. 다시 연결될 때까지 마지막으로 받은 상태를 흐리게 표시합니다 (버튼 잠금).'
    : stale
    ? `A(Mission Manager)가 응답하지 않습니다. 아래는 ${hms(S.lastAt.toISOString())}에 마지막으로 받은 상태입니다. 실제 진행과 다를 수 있습니다.`
    : 'A(Mission Manager)가 응답하지 않습니다. A 게이트웨이가 켜져 있는지 확인하세요.';
  if (!a.recovery_required && current) S.recSince = null;
  renderRecovery(a);
  const j = judgeHandoff(view, { wsConnected: S.ws, submitting: S.submitting || S.awaitingState });
  renderUnloadingAlert(j, false);
  renderAttention(s, a, j);
  renderNow(a, j, stale);
  renderSlots(a);
  renderRun(a);
  renderVisit(a, s.handoffs);
  renderTripSummary(a, current);
  renderJobs(view);
  renderRecent(s);
  renderDetail(a, s);
  renderMockTools(a);
  draw(a);
}

// 복구·미확인·칸 불일치는 일반 진행 문구보다 우선해서 위쪽에 표시
function renderAttention(s, a, j) {
  const open = (s.handoffs || []).filter((h) => OPEN.includes(h.status)).length
    + (s.job_requests || []).filter((r) => OPEN.includes(r.status)).length;
  const items = [];
  const rk = recoveryKind({ ...s, a_state: a });
  if (rk) items.push({ bag: '가방 이탈 · 주행 정지', slot: '칸 경보로 주행 정지', slot_cleared: '주행 정지 · A 확인 필요',
    home: 'HOME 복귀 중 정지', restart: 'A 재시작 · 위치 미확인', generic: recoverySlow(rk) ? 'A 복구 지연 · 확인 필요' : 'A 복구 확인 중' }[rk.kind]);
  const unknownSlots = (slotTiles(a) || []).filter((t) => t.occ === null).map((t) => `${t.n}번`);
  if (unknownSlots.length) items.push(`${unknownSlots.join('·')} 칸 센서 신호 없음`);
  if (a.bag_slots?.alarm) items.push('적재함 칸 불일치');
  else if (a.bag_slots && !a.waiting_confirmation && a.bag_slots.dispatch_ready === false) items.push('적재함 확인 필요 (출발 대기)');
  if (open) items.push(`결과 미확인 요청 ${open}건`);
  const el = $('#attention'); el.hidden = !items.length; el.textContent = items.join(' · ');
}

// recovery_required: A가 진행 중이던 목표의 결과를 확정하지 못한 상태. 웹에서는 풀 수 없다.
function renderRecovery(a) {
  const el = $('#recovery-banner');
  if (a.control_hold) { el.hidden = true; return; }
  el.hidden = !a.recovery_required;
  if (!a.recovery_required) return;
  if (a.bag_resume) {   // 가방 이탈로 멈춘 주행 (SIM): 재출발 승인은 현장 인계 화면에서만 (요청서 §5)
    const lost = (a.bag_resume.slots || []).map((n) => `${n}번`).join('·');
    el.innerHTML = `<b>${lost} 칸 가방 이탈 감지 — 주행 정지 요청됨</b>. 로봇이 완전히 멈춘 것을 확인한 뒤 원래 칸에 가방을 다시 넣어야 합니다.`
      + ' 재출발 조건(가방 복원·정지 확인)이 충족되면 현장 인계 화면에서 직원이 <b>재적재 확인 및 출발</b>을 누릅니다.'
      + ' 관제 화면에는 재출발 버튼이 없습니다. 원래 칸에 넣기만 해서는 출발하지 않습니다.';
    return;
  }
  const badSlot = a.bag_slots?.alarm ? (slotTiles(a) || []).find((t) => t.differs || t.occ === null) : null;
  if (badSlot) {   // 칸 경보로 주행이 멈춘 경우 (bag_resume 없음): 무엇을 되돌려야 하는지 먼저
    el.innerHTML = `<b>적재함 칸 불일치로 주행 정지</b> — ${badSlot.n}번 칸 ${badSlot.occ === null ? '센서 신호 없음' : badSlot.job ? '가방이 빠짐' : '비어 있어야 할 칸에서 무언가 감지됨'}. `
      + `현장에서 로봇이 멈춘 것을 확인한 뒤 ${badSlot.n}번 칸을 배정대로 되돌려 주세요. 되돌려도 풀리지 않으면 A 담당자에게 알려 주세요. 웹에서 직접 주행을 재개하지 않습니다.`;
    return;
  }
  const rk = recoveryKind({ ...S.snap, a_state: a }) || { kind: 'generic' };
  if (rk.kind === 'slot_cleared') {
    el.innerHTML = '<b>칸 경보로 주행 정지 — 칸은 원래대로 돌아왔지만 아직 정지 상태</b>. 현재 A에는 이 정지를 푸는 절차가 없어 기다려도 풀리지 않을 수 있습니다.'
      + ' 로봇 위치와 적재함을 확인하고 A 담당자에게 알려 주세요. 웹에서 직접 주행을 재개하지 않습니다.';
    return;
  }
  if (rk.kind === 'restart') {   // #56: 같은 장부로 재시작 — 점유만 남고 주문·진행·위치는 사라짐. 자동으로 풀리지 않음
    el.innerHTML = '<b>A 재시작 — 이전 물류 운행의 점유가 남아 있습니다.</b> 주문·진행 기록과 로봇 위치를 A가 잃었습니다.'
      + ' <b>로봇 위치 미확인</b>(HOME으로 보지 않음) · 미션 실행·새 인계·무적재 이동을 잠급니다.'
      + ' 기다려도 저절로 풀리지 않습니다. 현장에서 로봇 위치를 확인하고 A 담당자에게 알려 주세요(A1_MOCK 3절 정리 절차). 웹에서 풀 수 없습니다.';
    return;
  }
  if (rk.kind === 'home') {
    el.innerHTML = '<b>HOME 복귀 중 정지</b> — 적재·하역 확인은 모두 끝났고, HOME으로 가던 주행이 중단됐습니다(예: 경로 계산 실패).'
      + ' 로봇의 실제 위치를 확인하고 A·D 담당자에게 알려 주세요. 웹에서 직접 주행을 재개하지 않습니다. 현장 직원이 할 일은 없습니다.';
    return;
  }
  el.innerHTML = [
    recoverySlow(rk) ? '<b>A 복구 지연</b> — 10초 넘게 복구가 끝나지 않았습니다' : '<b>A 복구 확인 중</b> — A가 진행 중이던 이동의 결과를 확정하지 못했습니다',
    a.recovery_reason ? ` — <b>원인(A): ${esc(RECOVERY_REASON_KO[a.recovery_reason] || a.recovery_reason)}</b>.`   // #62 A 가 준 원인
      : ' (예: 이동 목표 중단, A 재시작, 로봇 위치·준비 신호 끊김).',   // 원인이 없는 옛 서버: 하나로 단정하지 않음
    allDone(a) ? ' <b>적재·하역 확인은 모두 끝났고</b>, HOME 복귀만 확인되지 않았습니다.' : '',
    ' 기존 목표의 도착이 확인돼 A가 풀어 주는 경우도 있지만, <b>주행 실패나 로봇 위치·준비 신호 끊김으로 멈춘 경우에는 신호가 돌아와도 저절로 풀리지 않습니다</b>(#56 · A1_MOCK 3절 관제 확인). 풀린 뒤에는 실행을 다시 요청합니다.',
    ' 오래 풀리지 않으면 로봇의 실제 위치를 확인하고 A 담당자에게 알려 주세요. 웹에서 직접 주행을 재개하지 않습니다.',
    ' 이 동안 보낸 인계 요청은 "A 복구 대기"로 남고, A가 복구를 끝낸 뒤에만 같은 요청으로 다시 보냅니다.',
  ].join('');
}

// ------------------------------------------------------------------ 진행 중인 주문
function renderNow(a, j, stale) {
  const step = j.step, goal = j.goal;
  const next = upcoming(a)[0];
  const queued = ['not_run', 'dispatching'].includes(j.phase) && a.steps?.find(x => x.step_id === next);
  const jobId = step?.job_id || queued?.job_id;
  const request = jobId && S.snap.job_requests?.find((r) => r.job_id === jobId);
  const route = j.route || (queued && jobRoute(S.snap, jobId));
  $('#now-job').innerHTML = jobId ? `${originLabel(request)} <b title="${esc(jobId)}">#${esc(shortJob(jobId))}</b>` : '';
  $('#now-route').innerHTML = route
    ? `<b>${esc(route.pickup)}</b> 수거 <span class="arrow">→</span> <b>${esc(route.dropoff)}</b> 전달`
    : a.auto_dispatch && !stale && a.mission_status === 'returning_home' ? '<b>HOME</b> 복귀'
    : a.auto_dispatch && !stale && a.robot?.at ? `<b>${esc(a.robot.at)}</b> 정차`
    : `<span class="muted">${(a.jobs || []).length ? '진행 중인 구간 없음' : '등록된 주문 없음'}</span>`;

  const wp = goal?.waypoint_id;
  const finalDelivery = step?.kind === 'DROPOFF' && a.steps.every(x => x === step || x.status === 'completed');
  const following = planNotice(a) || (next ? `다음 ${nextText(a, next)}` : finalDelivery ? '다음 HOME 복귀' : '');
  const [cls, text] = a.control_hold ? ['bad', a.control_hold.confirmed
    ? `관제 정지 중${wp ? ` · 현재 목표 ${esc(wp)}` : ''}` : '정지 요청 접수 · 결과 확인 중']
    : a.recovery_required && a.bag_resume ? ['bad', `${wp ? `${esc(toWp(wp))} 가던 중 정지 · ` : ''}${(a.bag_resume.slots || []).join('·')}번 칸 가방 이탈 · 원래 칸 복원 후 현장에서 재출발 승인`]
    : a.recovery_required && ((wp === 'HOME' && !goal?.step_id) || allDone(a)) ? ['bad', 'HOME 복귀 중 정지 · 로봇 위치 확인 필요']
    : a.recovery_required ? ['warn', `${wp ? `${esc(wp)} · ` : ''}복구 확인 중`]
    : j.phase === 'offline' ? ['bad', esc(j.block)]
    : motionUnconfirmed(a) ? ['warn', `${esc(wp)} · ${KO.motion_unknown}`]
    : j.phase === 'arrived' && notObserved(j, a) ? ['warn', `${esc(wp)} 도착 · 센서 상태 확인 중 (도착 뒤 표본 대기)`]
    : j.phase === 'arrived' ? [j.block ? 'warn' : 'wait', `${esc(wp)} 도착 · ${j.kind} 확인 대기`]
    : j.phase === 'moving' && a.bag_slots && (a.bag_slots.alarm || a.bag_slots.dispatch_ready === false) ? ['warn', `${esc(toWp(wp))} 이동 중 · 적재함 상태가 배정과 다릅니다 (도착해도 되돌리기 전에는 인계 불가)`]
    : j.phase === 'moving' ? ['move', `${esc(toWp(wp))} 이동 중 · 도착하면 ${j.kind}`]
    : j.phase === 'dispatching' && a.bag_slots && (a.bag_slots.alarm || a.bag_slots.dispatch_ready === false)
      ? ['warn', '출발 대기 · 적재함 상태가 배정과 다릅니다']
    : j.phase === 'dispatching' ? ['move', (a.steps || []).some((x) => x.status === 'completed')   // 휴대폰과 같은 기준: 첫 출발이면 인계 전
      ? '다음 지점 준비 중 <span class="small">(인계 수락됨)</span>' : '수거지로 출발 준비 중']
    : j.phase === 'returning' ? ['move', 'HOME 복귀 중 <span class="small">(인계 없음)</span>']
    : j.phase === 'completed' ? ['done', '모든 인계와 HOME 복귀가 끝났습니다']
    : planFailed(a) && a.auto_dispatch ? ['warn', planNotice(a)]
    : j.phase === 'not_run' ? ['idle', a.auto_dispatch ? '접수 완료 · 배차 준비 중' : '접수 완료 · 출발 승인 대기']
    : ['idle', a.auto_dispatch ? '새 운반 주문 대기 중' : '대기 중'];
  $('#now-status').className = `now-status ${cls}`;
  $('#now-status').innerHTML = `<div>${text}</div>${following && step && !a.recovery_required && !stale && !a.control_hold
    ? `<div class="small">${following}</div>` : ''}`;

  // 인계 버튼 (판정은 common.js judgeHandoff, 현장 화면과 같다)
  const box = $('#now-action');
  if (a.auto_dispatch) {
    box.textContent = j.phase === 'arrived' && !a.control_hold
      ? j.block || (j.canConfirm ? `${j.target}번 칸 적외선 일치 · 휴대폰 확인 대기` : '적외선 상태 확인 중') : '';
    return;
  }
  if (j.phase !== 'arrived') { box.innerHTML = ''; return; }
  const slotTxt = j.target ? `${j.target}번 칸 ` : '';
  let html;
  if (j.openEvent) {
    html = `<p class="small err">${j.requiresRun
        ? `${esc(j.block)} 승인 후 같은 요청을 자동으로 다시 보냅니다 (${esc(j.openEvent.event_id)}).`
        : j.openEvent.status === 'RECOVERY_PENDING'
        ? `A가 복구 확인 중이라 요청 ${esc(j.openEvent.event_id)} 을(를) 아직 처리하지 않았습니다. 복구가 끝나면 같은 요청으로 다시 보냅니다.`
        : `이전 요청 ${esc(j.openEvent.event_id)} 의 결과를 모릅니다 (${esc(KO[j.openEvent.status])}). 같은 요청으로 재전송합니다.`}</p>
      <button class="confirm wide" data-retry="${esc(j.openEvent.event_id)}" ${j.requiresRun ? 'disabled' : ''}>재전송</button>`;
  } else {
    const hint = j.block ? `<p class="small err">${esc(j.block)}</p>`
      : notObserved(j, a) ? '<p class="small">도착 뒤 두 칸의 센서 상태를 확인하고 있습니다. 가방은 그대로 두세요.</p>'
      : j.waitSensor ? `<p class="small">${j.target}번 칸${j.step.kind === 'PICKUP' ? '에 가방을 넣어' : '에서 가방을 꺼내'} 주세요. 센서가 확인되면 버튼이 켜집니다.</p>`
      : needsDropoffConfirmation(j) ? `<p><strong>${j.target}번 칸이 비었습니다.</strong> 수령인에게 전달한 뒤 <strong>하역 확인</strong>을 눌러 주세요.</p>`
      : j.tiles ? '' : `<p class="small">${j.step.kind === 'PICKUP' ? '가방을 실은 뒤' : '가방을 내린 뒤'} 누르세요 <span class="muted">(센서 미사용 · 수동 인계)</span></p>`;
    html = `${hint}<button class="confirm wide" data-handoff="${esc(j.step.step_id)}" ${j.canConfirm ? '' : 'disabled'}>${
      S.submitting || S.awaitingState ? '확인 중…' : j.waitSensor ? '센서 확인 대기' : `${slotTxt}${j.kind} 확인`}</button>
      ${stale ? '<p class="small err">A 응답 없음: 다시 응답하면 최신 상태로 판단합니다.</p>' : ''}
      ${j.last && j.last.status === 'REJECTED' ? `<p class="small err">직전 요청이 거부됨${j.last.last_error ? ` — ${esc(reasonKo(j.last.last_error))}`
        : j.tiles ? ' — A가 사유를 주지 않았습니다. 대상 칸 센서가 맞아 버튼이 켜지면 다시 누르세요 (새 요청)' : ' — 실제로 인계했다면 다시 누르세요 (새 요청)'}</p>` : ''}`;
  }
  box.innerHTML = html;
  box.querySelectorAll('[data-handoff]').forEach((b) => b.onclick = () => sendHandoff(a.mission_id, b.dataset.handoff));
  box.querySelectorAll('[data-retry]').forEach((b) => b.onclick = () => retryHandoff(b.dataset.retry, b));
}

async function sendHandoff(missionId, stepId) {
  if (S.submitting) return;
  S.submitting = true; render();                  // 누른 즉시 잠금
  try {
    const r = await api('/api/handoffs', { method: 'POST', body: JSON.stringify({ mission_id: missionId, step_id: stepId }) });
    msg(`${r.event_id}: ${KO[r.status]}`, r.status === 'ACCEPTED');
  } catch (e) { msg(e.message); }
  finally { S.awaitingState = !(await refresh(S)); S.submitting = false; render(); }   // 최신 상태·기록과 대조한 뒤 잠금 해제
}

async function retryHandoff(id, btn) {
  if (btn) btn.disabled = true;
  try { const r = await api(`/api/handoffs/${encodeURIComponent(id)}/retry`, { method: 'POST' });
        msg(`${r.event_id} 재전송: ${KO[r.status]}`, r.status === 'ACCEPTED'); }
  catch (e) { msg(e.message); }
  if (btn) btn.disabled = false;
}

// ------------------------------------------------------------------ 적재함 (센서 감지 + 확정 주문)
function renderSlots(a) {
  const tiles = slotTiles(a);
  $('#slot-summary').textContent = !tiles && a.auto_dispatch ? '센서 연결 확인 필요' : slotSummary(tiles);
  $('#handoff-hint').hidden = !!a.control_hold || a.mission_status === 'completed' || !!a.auto_dispatch;
  $('#handoff-hint').textContent = tiles
    ? a.auto_dispatch ? '휴대폰 확인과 두 칸의 감지 상태가 일치하면 출발합니다.'
    : '센서 확인 후 현장 인계 화면에서도 적재·하역을 확인할 수 있습니다.'
    : '센서 미사용 시 적재·하역은 PC 관제 화면에서만 확인합니다.';
  if (!tiles) {
    $('#slots').innerHTML = a.auto_dispatch ? '<div class="slot none">센서 연결을 확인할 때까지 인계할 수 없습니다.</div>'
      : '<div class="slot none">센서 미사용 — 적재·하역은 버튼으로 수동 확인합니다</div>';
    return;
  }
  const label = { detected: '● 감지됨', empty: '○ 비어 있음', unknown: '? 확인 필요' };
  $('#slots').innerHTML = tiles.map((t) => `
    <div class="slot ${t.state}${t.target ? ' target' : ''}${t.mismatch ? ' mismatch' : ''}">
      <div class="slot-n">${t.target ? '▶ ' : ''}${t.n}번 칸</div>
      <div class="slot-v">${label[t.state]}</div>
      <div class="small">${t.job ? `주문 <b>#${esc(shortJob(t.job))}</b>` : t.pending ? `주문 <b>#${esc(shortJob(t.pending))}</b> · 적재 예정` : '배정 없음'}${t.target ? ' · 인계 대상' : ''}${t.mismatch ? ' · <b>불일치</b>' : ''}</div>
    </div>`).join('');
}

// ------------------------------------------------------------------ 관제 및 예외 복구
function holdStatus(a) {
  return a.control_hold ? (a.control_hold.confirmed ? 'hold_confirmed' : 'hold_pending') : null;
}
const planBadge = (status) => status === 'deferred' ? '<span class="st st-deferred">계획 변경 보류</span>'
  : status ? badge(status) : '';
function renderRun(a) {
  // 미션 상태 (#mission-status: PR #32 slot_lab verify_browser.py 가 '완료'를 확인한다)
  // A의 active는 주문 등록 직후부터 인계 대기까지 포함한다.
  const status = a.control_hold ? holdStatus(a) : a.recovery_required ? 'recovery_required'
    : motionUnconfirmed(a) ? 'motion_unknown'
    : a.mission_status === 'active' && a.waiting_confirmation ? 'waiting_confirmation'
    : a.mission_status === 'active' && !a.current_goal ? 'pending'
    : a.mission_status;
  $('#mission-status').innerHTML = a.mission_id ? badge(status) : '';
  $('#run-state').innerHTML = a.mission_id && a.mission_status !== 'completed' && !a.recovery_required
    ? badge(a.run_authorized ? 'run_on' : a.current_goal ? 'run_unapproved' : 'run_off') : '';
  $('#plan-line').innerHTML = a.mission_id
    ? [(['failed', 'timeout', 'rejected'].includes(a.plan_status) ? planBadge(a.plan_status) : ''),
       a.ready === false ? '<span class="err">로봇 준비 상태 확인 필요</span>' : ''].filter(Boolean).join(' · ')
    : '';
  // 무적재 이동이 A의 활성 명령이거나 E가 보낸 무적재 명령의 결과가 불확실하면 새 미션 실행을 잠근다 (A1_MOCK.md 2절).
  // 화면 잠금일 뿐이고 최종 판정은 A (직접 요청하면 A가 outcome=rejected, reason=owner_busy 로 거절)
  const nav = S.snap?.nav, navLock = nav?.lock && !a.run_authorized ? nav.lock : null;
  const canRun = S.ws && !!S.snap?.a_connected && (a.steps || []).length > 0 && !a.run_authorized && !a.recovery_required
    && a.mission_status !== 'completed' && !navLock && S.running !== a.mission_id;
  const control = !!a.auto_dispatch;
  const hold = a.control_hold;
  const live = !!(S.ws && S.snap?.a_connected && a.mission_id);
  $('#control').hidden = !control;
  $('.navlink').hidden = control || !live;
  $('#where').hidden = control;
  $('#control-note').hidden = !control || a.mission_status === 'completed';
  if (S.controlError && live && (a.mission_id !== S.controlError.mission || !!hold === S.controlError.wantHold))
    S.controlError = null;
  $('#control-error').hidden = !control || !S.controlError;
  $('#control-error').textContent = S.controlError?.message || '';
  $('#job-form').hidden = control || !S.lastA;
  $('#sensor-enabled').hidden = control;
  const recoveryAction = canRun && !hold && (a.handoff_requires_run || a.recovery_reason || a.dispatch_pending === false);
  $('#run-btn').hidden = !S.lastA || (control && !recoveryAction);
  if (control) {
    $('#run-state').textContent = '';
    const idle = !a.steps?.length && !a.current_goal;
    $('#hold-btn').textContent = S.holding && !hold ? '정지 요청 중…' : idle ? '배차 일시 정지' : '운행 정지';
    $('#hold-btn').hidden = !!hold;
    $('#hold-btn').disabled = !live || S.holding || a.mission_status === 'completed';
    $('#release-btn').hidden = !hold;
    $('#release-btn').textContent = hold?.separate_recovery || a.mission_status === 'completed'
      ? '관제 정지만 해제' : idle ? '자동 배차 재개' : '정지 해제 및 운행 재개';
    $('#release-btn').disabled = !live || S.holding || !hold?.can_release;
    $('#control-note').textContent = !live ? '연결 확인 필요' : !hold
      ? (idle ? '주문이 들어오면 준비 상태를 확인하고 자동 출발합니다.' : '이상 상황에서는 상단에서 운행을 정지하세요.') : !hold.confirmed
      ? '정지 요청 접수 · 기존 목표 종료 확인 중' : !hold.can_release
      ? '정지 유지 · 로봇과 적재함 상태를 확인하세요.' : '정지 유지 · 현장 확인 후 재개하세요.';
  }
  $('#run-btn').disabled = !canRun || !!hold;
  $('#run-lock').hidden = !navLock;
  $('#run-lock').textContent = navLock === 'nav_active' && nav.active_state === 'REVIEW' ? `무적재 이동 결과 관제 확인 대기 (${String(nav.active_command_id).slice(0, 8)}…, REVIEW) — 미션 실행 잠금`
    : navLock === 'nav_active' ? `무적재 이동 중 (${String(nav.active_command_id).slice(0, 8)}…) — 끝날 때까지 미션 실행 잠금`
    : navLock === 'nav_unconfirmed' ? '무적재 이동 결과 확인 중 — 확인될 때까지 미션 실행 잠금'
    : navLock === 'nav_needs_approval' ? '무적재 이동이 취소·실패로 끝나 재승인 대기 — 미션 실행 잠금' : '';
  $('#run-btn').textContent = control ? '복구 후 운행 재개' : a.mission_status === 'completed' ? '미션 완료' : a.run_authorized ? '실행 중' : '미션 실행 요청';
  renderOrderForm(a);
}

// 주문 등록: A가 받을 수 없는 상태면 미리 잠그고 이유를 보여 준다 (A가 최종 판단 — 잠금은 안내용)
const FORM_HINT = '운행 중 주문을 추가해도 현재 목표는 유지됩니다.';
function renderOrderForm(a) {
  const block = !S.ws ? '웹 연결이 끊겨 주문을 보낼 수 없습니다.' : orderBlock(a, S.snap?.a_connected);
  S.orderBlocked = !!block;
  orderFormState();
  const m = $('#form-msg');
  if (block) { m.className = 'small warn'; m.textContent = block; S.formLocked = true; }
  else if (S.formLocked) { m.className = 'small muted'; m.textContent = FORM_HINT; S.formLocked = false; }
}

// ------------------------------------------------------------------ 방문 순서 (HOME 출발 → … → HOME 복귀)
function renderVisit(a, handoffs) {
  const steps = a.steps || [];
  if (!steps.length) { $('#visit-seq').innerHTML = ''; return; }
  // 끝난 단계는 이 미션의 수락된 인계 순서대로, 없으면 A 단계 목록 순서
  const doneOrder = (handoffs || []).filter((h) => h.mission_id === a.mission_id && h.status === 'ACCEPTED')
    .sort((x, y) => String(x.updated_at).localeCompare(String(y.updated_at))).map((h) => h.step_id);
  const done = [...new Set([...doneOrder, ...steps.filter((x) => x.status === 'completed').map((x) => x.step_id)])]
    .filter((id) => steps.some((x) => x.step_id === id && x.status === 'completed'));
  const cur = a.current_goal?.step_id;
  const ids = [...new Set([...done, ...(cur ? [cur] : []), ...upcoming(a)])];
  const homeNow = a.current_goal && !cur;
  const items = [`<span class="v done">HOME 출발</span>`,
    ...ids.map((id) => `<span class="v ${done.includes(id) ? 'done' : id === cur ? 'now' : ''}" title="${esc(id)}">${nextText(a, id)}</span>`),
    planNotice(a) && !homeNow ? `<span class="v pending">${planNotice(a)}</span>`
      : `<span class="v ${homeNow ? 'now' : a.mission_status === 'completed' ? 'done' : ''}">HOME 복귀</span>`];
  $('#visit-seq').innerHTML = items.join('<span class="sep">→</span>');
}

function renderTripSummary(a, current) {
  const jobs = a.jobs || [];
  const delivered = jobs.filter((job) => job.status === 'completed').length;
  $('#order-count').textContent = current ? `총 ${jobs.length}건 · 전달 완료 ${delivered}건` : '';
  $('#map-summary').textContent = !current ? '상태 확인 중'
    : a.control_hold ? (a.control_hold.confirmed ? '관제 정지 중' : '정지 확인 중')
    : a.recovery_required ? '복구 확인 중' : a.mission_status === 'completed' ? '운행 완료'
    : a.mission_status === 'returning_home' ? 'HOME 복귀 중' : !jobs.length ? '운행 대기'
    : a.ready === false ? '준비 대기' : a.auto_dispatch ? (a.waiting_confirmation ? '인계 대기' : a.run_authorized ? '운행 중' : '배차 준비 중')
    : a.run_authorized === true ? '운행 승인' : '승인 대기';
}

// ------------------------------------------------------------------ 주문별 진행 (A 상태)
// 접수 화면은 안내용이다. 주문 수락과 운행 승인은 A의 상태를 따른다.
function originLabel(request) {
  switch (request?.origin) {
    case 'phone': return '휴대폰 요청';
    case 'kiosk': return '직원 접수';
    case 'pc': return '관제 접수';
    default: return '미상';
  }
}

function renderPhoneRequest(view, steps) {
  const box = $('#phone-request');
  const a = view.a_state;
  // 최신 접수부터 표시하고 수거를 시작하면 진행 중인 주문으로 넘긴다.
  const request = (view.job_requests || []).find((r) => r.origin === 'phone' && r.status === 'ACCEPTED'
    && r.mission_id === a.mission_id && steps[r.job_id]?.PICKUP?.status === 'pending');
  box.hidden = !!a.auto_dispatch || !!a.control_hold || !request || !S.ws || !view.a_connected || a.recovery_required
    || a.handoff_requires_run || motionUnconfirmed(a);
  if (box.hidden) { box.replaceChildren(); return; }
  const action = a.ready !== true ? '로봇 준비 상태를 확인하세요.'
    : a.run_authorized ? (a.current_goal ? `현재 목표 ${esc(a.current_goal.waypoint_id)} 유지 · 해당 지점의 인계를 먼저 마치세요.` : '운행 중입니다. 다음 수거 순서를 기다려 주세요.')
    : a.auto_dispatch ? '배차를 준비하고 있습니다.'
    : $('#run-btn').disabled ? '출발 승인 대기 중입니다.' : '출발 승인 필요 · 아래에서 미션 실행을 요청하세요.';
  const html = `<strong>휴대폰 요청</strong> <b>${esc(request.pickup)} → ${esc(request.dropoff)}</b>
    <span title="${esc(request.job_id)}">#${esc(shortJob(request.job_id))}</span><div>${action}</div>`;
  if (box.innerHTML !== html) box.innerHTML = html;
}

function renderJobs(view) {
  const a = view.a_state || {};
  const steps = {}; (a.steps || []).forEach((x) => { (steps[x.job_id] ||= {})[x.kind] = x; });
  renderPhoneRequest(view, steps);
  const requests = new Map((view.job_requests || []).map((r) => [r.job_id, r]));
  const b = a.bag_slots, cur = a.current_goal?.step_id;
  const stepBadge = (s) => !s ? '' : badge(a.control_hold && s.step_id === cur ? holdStatus(a)
    : s.status === 'executing' && motionUnconfirmed(a) ? 'motion_unknown' : s.status);
  const jobs = [...(a.jobs || [])];
  if (a.auto_dispatch) {
    const planned = [cur, ...upcoming(a)].filter(Boolean);
    const rank = job => {
      if (job.status === 'completed') return Infinity;
      const i = planned.findIndex(id => Object.values(steps[job.job_id] || {}).some(x => x.step_id === id));
      return i < 0 ? planned.length : i;
    };
    jobs.sort((a, b) => rank(a) - rank(b));
  }
  $('#job-table tbody').innerHTML = jobs.map((j) => {
    const p = steps[j.job_id]?.PICKUP, d = steps[j.job_id]?.DROPOFF;
    const held = b ? (b.jobs || []).indexOf(j.job_id) : -1;
    const planned = b && b.target_slot && p && cur === p.step_id;
    const slot = !b ? '<span class="muted">-</span>' : held >= 0 ? `${held + 1}번` : planned ? `${b.target_slot}번 <span class="muted small">(적재 예정)</span>` : '<span class="muted">-</span>';
    const now = (p && cur === p.step_id) || (d && cur === d.step_id);
    let state = badge(j.status === 'active' ? 'job_active' : j.status);
    if (a.auto_dispatch && j.status !== 'completed' && !a.recovery_required) {
      if (now && a.control_hold) state = badge(holdStatus(a));
      else if (now && !motionUnconfirmed(a)) state = a.waiting_confirmation ? '인계 대기' : cur === p?.step_id ? '수거 이동 중' : '전달 이동 중';
      else if (!now && held >= 0) state = '적재 완료';
      else if (!now && planNotice(a)) state = '순서 대기';
    }
    return `<tr class="${now ? 'now' : ''}"><td><b class="jobno" title="${esc(j.job_id)}" aria-label="주문 ${esc(j.job_id)}">#${esc(shortJob(j.job_id))}</b> <span class="order-source">${originLabel(requests.get(j.job_id))}</span></td><td>${esc(p?.waypoint_id)} → ${esc(d?.waypoint_id)}</td>
      <td>${slot}</td><td>${stepBadge(p)}</td><td>${stepBadge(d)}</td><td>${state}</td></tr>`;
  }).join('') || '<tr><td colspan="6" class="muted">키오스크나 휴대폰으로 접수한 주문이 여기에 표시됩니다.</td></tr>';
}

// ------------------------------------------------------------------ 최근 인계 · 오류 · 재전송
function handoffWhere(stepId) {
  const m = /^(.*)-(PICKUP|DROPOFF)$/.exec(stepId || '');
  if (!m) return { kind: '-', at: '', route: null, job: '' };
  const route = jobRoute(S.snap, m[1]), pickup = m[2] === 'PICKUP';
  return { kind: pickup ? '적재' : '하역', at: route ? (pickup ? route.pickup : route.dropoff) : '', route, job: m[1] };
}
function handoffRetryButton(h, s) {
  if (!S.lastA || S.lastA.auto_dispatch || !OPEN.includes(h.status)) return '';
  // 수동 모드는 연결 복구 후 같은 ID로 기존 영수증을 조회할 수 있다.
  const a = s.a_state;
  const held = !S.ws || !s.a_connected || (h.status === 'RECOVERY_PENDING' && (
    !a?.mission_id || a.mission_id !== h.mission_id || a.recovery_required !== false || a.handoff_requires_run
  ));
  const lock = held ? ' disabled title="해당 미션의 복구 및 재승인을 기다립니다"' : '';
  return `<button class="retry small" data-hretry="${esc(h.event_id)}"${lock}>재전송</button>`;
}
function orderRetryButton(r, s) {
  if (!S.ws || !s.a_connected || !S.lastA || S.lastA.auto_dispatch) return '';
  return ['PENDING_SEND', 'UNCONFIRMED'].includes(r.status)
    ? `<button class="retry small" data-jretry="${esc(r.request_id)}">재전송</button>` : '';
}
function renderRecent(s) {
  const cur = s.a_state?.mission_id || S.lastA?.mission_id;
  const rows = [
    ...(s.handoffs || []).map((h) => ({ t: h.updated_at, h })),
    ...(s.job_requests || []).map((r) => ({ t: r.updated_at, r })),
    ...(s.events || []).filter((e) => !cur || !e.mission_id || e.mission_id === cur).map((e) => ({ t: e.t, e })),
  ].sort((x, y) => String(y.t).localeCompare(String(x.t))).slice(0, 10);
  $('#recent').innerHTML = rows.map(({ t, h, r, e }) => {
    if (e) {
      return `<li class="ev ev-${esc(e.level)}"><span class="t">${hms(t)}</span><span><b>${esc(e.text)}</b></span>
        <span class="st ev-tag ev-${esc(e.level)}">${{ ok: '해제', info: '안내', warn: '경고', bad: '정지' }[e.level] || esc(e.level)}</span></li>`;
    }
    if (h) {
      const w = handoffWhere(h.step_id), other = cur && h.mission_id !== cur;
      return `<li class="${other ? 'other-mission' : ''}"><span class="t">${hms(t)}</span>
        <span><b title="${esc(h.step_id)}">${esc(w.at || '-')} ${w.kind} 확인 #${esc(shortJob(String(h.step_id).replace(/-(PICKUP|DROPOFF)$/, '')))}</b> <span class="muted small">${w.route ? `${esc(w.route.pickup)} → ${esc(w.route.dropoff)}` : ''}${other ? ' · 이전 미션' : ''}</span></span>
        ${badge(h.status)}${h.attempts > 1 ? `<span class="small muted">${h.attempts}회 전송</span>` : ''}
        ${h.last_error ? `<span class="small err">${esc(reasonKo(h.last_error))}</span>` : h.status === 'REJECTED' ? '<span class="small err">A가 사유를 주지 않음</span>' : ''}
        ${handoffRetryButton(h, s)}</li>`;
    }
    return `<li><span class="t">${hms(t)}</span><span><b title="${esc(r.job_id || r.request_id)}">${originLabel(r)} · ${esc(r.pickup)} → ${esc(r.dropoff)}${r.job_id ? ` #${esc(shortJob(r.job_id))}` : ''}</b></span>
      ${badge(r.status)}${r.attempts > 1 ? `<span class="small muted">${r.attempts}회 전송</span>` : ''}
      ${r.last_error || r.reason ? `<span class="small err">${esc(reasonKo(r.last_error || r.reason))}</span>` : ''}
      ${orderRetryButton(r, s)}</li>`;
  }).join('') || '<li class="muted">기록 없음</li>';
  bindRetry($('#recent'));
}
function bindRetry(root) {
  root.querySelectorAll('[data-hretry]').forEach((b) => b.onclick = () => retryHandoff(b.dataset.hretry, b));
  root.querySelectorAll('[data-jretry]').forEach((b) => b.onclick = async () => {
    b.disabled = true;
    try { const r = await api(`/api/job-requests/${encodeURIComponent(b.dataset.jretry)}/retry`, { method: 'POST' }); msg(`${r.request_id} 재전송: ${KO[r.status]}`, r.status === 'ACCEPTED'); }
    catch (e) { msg(e.message); b.disabled = false; }
  });
}

// ------------------------------------------------------------------ 상세 기록 (UUID·비용표·전체 발신 기록)
function renderDetail(a, s) {
  if ($('#detail').hidden) return;
  $('#mission-detail').innerHTML = a.mission_id ? `<dl class="kv">
      <dt>미션 ID</dt><dd class="mono">${esc(a.mission_id)}</dd>
      <dt>출처</dt><dd>${esc(a.source || '-')}</dd>
      <dt>계획</dt><dd>v${a.active_version ?? 0} ${planBadge(a.plan_status)}</dd>
      <dt>비용표</dt><dd class="mono">${esc(a.cost_revision || '-')}</dd>
      <dt>현재 목표</dt><dd class="mono">${esc(a.current_goal ? `${a.current_goal.step_id || 'HOME 복귀'} @ ${a.current_goal.waypoint_id}` : '-')}</dd>
      <dt>남은 순서</dt><dd class="mono">${esc(planNotice(a) || upcoming(a).join(' → ') || '-')}</dd>
      ${a.deferred_order ? `<dt>보류 계획</dt><dd class="mono">${esc(a.deferred_order.join(' → '))}</dd>` : ''}
      ${a.bag_slots ? `<dt>bag_slots</dt><dd class="mono">${esc(JSON.stringify(a.bag_slots))}</dd>` : ''}
    </dl>` : '<span class="muted">미션 없음</span>';
  const cur = a.mission_id;
  $('#handoff-table tbody').innerHTML = (s.handoffs || []).slice(0, 30).map((h) => {
    const w = handoffWhere(h.step_id), other = cur && h.mission_id && h.mission_id !== cur;
    return `<tr${other ? ' class="other-mission" title="이전 미션의 기록"' : ''}>
    <td class="mono">${esc(h.event_id)}</td>
    <td><b>${esc(w.kind)}</b>${w.at ? ` @ <b>${esc(w.at)}</b>` : ''}<div class="small muted mono">${esc(h.step_id)}</div></td>
    <td>${w.route ? `${esc(w.route.pickup)} → ${esc(w.route.dropoff)}` : '-'}<div class="small muted">${esc(w.job)}${other ? ' · 이전 미션' : ''}</div></td>
    <td>${badge(h.status)}${h.last_error ? `<div class="small muted">${esc(h.last_error)}</div>` : ''}</td>
    <td>${h.attempts}</td><td class="small">${hms(h.updated_at)}</td>
    <td>${handoffRetryButton(h, s)}</td></tr>`;
  }).join('') || '<tr><td colspan="7" class="muted">기록 없음</td></tr>';
  $('#jobreq-table tbody').innerHTML = (s.job_requests || []).slice(0, 30).map((r) => `<tr>
    <td class="mono">${esc(r.request_id)}</td><td>${esc(r.pickup)} → ${esc(r.dropoff)}</td>
    <td>${badge(r.status)}${r.last_error || r.reason ? `<div class="small muted">${esc(reasonKo(r.last_error || r.reason))}</div>` : ''}</td>
    <td>${esc(r.job_id || '-')}</td><td>${r.attempts}</td>
    <td>${orderRetryButton(r, s)}</td></tr>`).join('')
    || '<tr><td colspan="6" class="muted">기록 없음</td></tr>';
  bindRetry($('#detail'));
}

// ------------------------------------------------------------------ MOCK 시험 도구
function renderMockTools(a) {
  if (S.config.run_mode !== 'MOCK') return;
  const tools = $('#mock-tools');
  if (S.lastA && !tools.dataset.initialized) {
    tools.open = !a.auto_dispatch;
    tools.dataset.initialized = 'true';
  }
  const rb = $('#recovery-toggle'); rb.classList.toggle('armed', !!a.recovery_required);
  rb.textContent = a.recovery_required ? 'A 복구 완료 처리' : 'A 재시작(복구 대기)';
  const tiles = slotTiles(a);
  $('#sensor-enabled').textContent = tiles ? '센서 미연동으로' : '센서 연동으로';
  $('#sensor-auto').disabled = !tiles || !!$('#sensor-auto').dataset.fixed;
  // 칸마다 상태를 직접 고른다 (현재 값은 눌린 모양)
  const opts = [['true', '감지'], ['false', '비어 있음'], ['null', '미확인']];
  $('#sensor-buttons').innerHTML = (tiles || []).map((t) => `<span class="seg"><b>${t.n}번</b>${opts.map(([v, name]) =>
    `<button type="button" data-slot="${t.n}" data-value="${v}" class="${String(t.occ) === v ? 'on' : ''}">${name}</button>`).join('')}</span>`).join('');
  $('#sensor-buttons').querySelectorAll('[data-slot]').forEach((b) => b.onclick = () =>
    api('/api/mock/sensors', { method: 'POST', body: JSON.stringify({ slot: +b.dataset.slot, value: JSON.parse(b.dataset.value) }) }));
}

// ------------------------------------------------------------------ 지도
const canvas = $('#map'), ctx = canvas.getContext('2d');
// ------------------------------------------------------------------ 배경 지도 (Nav2 점유 격자, 표시 전용)
// 서버가 지도 yaml·pgm의 색만 바꾼다. 경로 계산에는 원본을 사용한다.
async function loadMap(meta) {
  const response = await fetch(meta.image_url, {signal: AbortSignal.timeout(5000)});
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  const buf = new Uint8Array(await response.arrayBuffer());
  let i = 0; const tok = [];
  while (tok.length < 4) {                                       // 헤더: P5 W H maxval (주석 # 무시)
    while (i < buf.length && /\s/.test(String.fromCharCode(buf[i]))) i++;
    if (i >= buf.length) throw new Error('지도 헤더 누락');
    if (buf[i] === 35) { while (i < buf.length && buf[i] !== 10) i++; continue; }
    let t = ''; while (i < buf.length && !/\s/.test(String.fromCharCode(buf[i]))) t += String.fromCharCode(buf[i++]);
    tok.push(t);
  }
  i++;                                                            // maxval 뒤 공백 1바이트
  if (tok[0] !== 'P5') throw new Error('PGM(P5) 지도만 지원');
  const W = +tok[1], H = +tok[2], max = +tok[3];
  if (![W, H, max].every((v) => Number.isInteger(v) && v > 0) || max > 255 || buf.length - i !== W * H)
    throw new Error('지도 크기 또는 형식 오류');
  const off = document.createElement('canvas'); off.width = W; off.height = H;
  const c2 = off.getContext('2d'), img = c2.createImageData(W, H);
  const wall = [191, 207, 222, 255], free = [251, 253, 255, 255], unknown = [222, 230, 239, 255];
  for (let k = 0; k < W * H; k++) {
    const shade = buf[i + k] / max;
    const occupancy = meta.negate ? shade : 1 - shade;
    img.data.set(occupancy > meta.occupied_thresh ? wall :
      occupancy < meta.free_thresh ? free : unknown, k * 4);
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
  if (!S.map?.grid) return null;
  const key = `${a[0].toFixed(1)},${a[1].toFixed(1)}>${b[0].toFixed(1)},${b[1].toFixed(1)}`;
  if (!S.paths.has(key)) { if (S.paths.size > 200) S.paths.clear(); S.paths.set(key, gridPath(S.map.grid, a, b)); }
  return S.paths.get(key);   // null이면 길 없음
}

// MOCK 서버는 지점 사이를 직선 보간한다. 지도에서는 같은 진행률로 예상 경로를 잘라
// 현재 점과 남은 선을 함께 그린다. 외부 위치는 보정하지 않는다.
function mockRemainingPath(a) {
  const leg = a.robot?.mock_leg, goal = S.wps[a.robot?.moving_to ?? (a.control_hold && a.current_goal?.waypoint_id)];
  if (S.config.run_mode !== 'MOCK' || a.source !== 'MOCK' || !S.map?.grid || !leg || !goal) return null;
  const path = routeSegment([leg.start.x, leg.start.y], [goal.x, goal.y]);
  if (!path) return [];  // 연결할 길이 없으면 벽 위에 위치를 추정하지 않는다.
  const lengths = path.slice(1).map(([x, y], i) => Math.hypot(x - path[i][0], y - path[i][1]));
  let distance = leg.progress * lengths.reduce((sum, len) => sum + len, 0);
  for (const [i, len] of lengths.entries()) {
    if (len > 0 && distance < len) {
      const [x, y] = path[i], [u, v] = path[i + 1], t = distance / len;
      return [[x + (u - x) * t, y + (v - y) * t], ...path.slice(i + 1)];
    }
    distance -= len;
  }
  return [path.at(-1)];
}

// 짧은 꺾임이나 도착 지점에 화살표가 겹치지 않게 한 구간에만 그린다.
function drawDirection(points) {
  let longest = 54, arrow;
  for (let i = 1; i < points.length; i++) {
    const [x, y] = points[i - 1], [u, v] = points[i];
    const length = Math.hypot(u - x, v - y);
    if (length <= longest) continue;
    longest = length;
    arrow = [(x + u) / 2, (y + v) / 2, Math.atan2(v - y, u - x)];
  }
  if (!arrow) return;
  ctx.save();
  ctx.translate(arrow[0], arrow[1]);
  ctx.rotate(arrow[2]);
  ctx.fillStyle = '#1d4ed8';
  ctx.beginPath(); ctx.moveTo(10, 0); ctx.lineTo(-7, -7); ctx.lineTo(-7, 7); ctx.fill();
  ctx.restore();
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
  const g = S.map ? Infinity : (v.b.maxX - v.b.minX > 15 ? 5 : 1);   // 격자 간격 (m) — 실제 지도가 있으면 격자 없음 (휴대폰 지도와 같게)
  ctx.lineWidth = 1; ctx.strokeStyle = '#eceef1';
  for (let x = Math.ceil(v.b.minX / g) * g; x <= v.b.maxX; x += g) { const [x1, y1] = px(x, v.b.minY, v), [, y2] = px(x, v.b.maxY, v); ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x1, y2); ctx.stroke(); }
  for (let y = Math.ceil(v.b.minY / g) * g; y <= v.b.maxY; y += g) { const [x1, y1] = px(v.b.minX, y, v), [x2] = px(v.b.maxX, y, v); ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y1); ctx.stroke(); }

  const stepWp = Object.fromEntries((a.steps || []).map((x) => [x.step_id, x.waypoint_id]));
  const target = a.current_goal ? a.current_goal.waypoint_id : null;
  // 방문 순서 (A 승인 순서). 실제 위치가 없으면(SIM) 현재 목표부터 그린다.
  const route = [];
  const remaining = mockRemainingPath(a);
  const position = remaining ? remaining[0] : a.robot && [a.robot.x, a.robot.y];
  if (position) route.push(position);
  const destinations = [target, ...upcoming(a).map(id => stepWp[id])].filter(Boolean);
  if (!planNotice(a) && ['active', 'returning_home'].includes(a.mission_status) && destinations.at(-1) !== 'HOME')
    destinations.push('HOME');
  for (const id of destinations) {
    const w = S.wps[id];
    if (w) route.push([w.x, w.y]);
  }
  const gap = $('#map-gap');
  const canDraw = !!S.map?.grid && route.length > 1;
  $('#lg-plan').hidden = !canDraw;
  gap.hidden = remaining?.length !== 0 && (!!S.map?.grid || route.length < 2);
  gap.textContent = S.map?.grid ? '지도에서 길을 찾지 못한 구간이 있습니다.'
    : S.config.map && !S.mapFailed ? '지도를 불러오는 중입니다.'
    : '지도가 없어 예상 경로를 표시할 수 없습니다. 방문 순서를 확인하세요.';
  if (canDraw) {
    ctx.lineWidth = 3; ctx.setLineDash([9, 7]);
    // 겹치는 복귀 경로보다 진행 중인 구간이 위에 보이도록 그린다.
    for (let i = route.length - 1; i >= 1; i--) {
      const seg = i === 1 && remaining?.length ? remaining : routeSegment(route[i - 1], route[i]);
      if (!seg) { gap.hidden = false; continue; }
      const active = i === 1 && position && target && !a.waiting_confirmation && !a.control_hold
        && !a.recovery_required && a.run_authorized && !motionUnconfirmed(a) && S.ws && S.snap?.a_connected;
      ctx.strokeStyle = active ? '#1d4ed8' : 'rgba(29,78,216,0.55)';
      const pixels = seg.map(([x, y]) => px(x, y, v));
      ctx.beginPath();
      pixels.forEach(([x, y], k) => k ? ctx.lineTo(x, y) : ctx.moveTo(x, y));
      ctx.stroke();
      if (active) drawDirection(pixels);
    }
    ctx.setLineDash([]);
  }
  // 지점: 휴대폰 무적재 지도와 같은 모양 — 점 위치에 작은 마름모, 이름표는 오른쪽 (로봇 점을 가리지 않게)
  for (const w of Object.values(S.wps)) {
    const [X, Y] = px(w.x, w.y, v);
    const now = w.id === target, home = w.id === 'HOME';
    const r = now ? 10 : 7;
    ctx.beginPath(); ctx.moveTo(X, Y - r); ctx.lineTo(X + r, Y); ctx.lineTo(X, Y + r); ctx.lineTo(X - r, Y); ctx.closePath();
    ctx.fillStyle = home ? '#475569' : S.config.pickups.includes(w.id) ? '#007c75' : '#d97706'; ctx.fill();
    ctx.strokeStyle = now ? '#7628b8' : '#fff'; ctx.lineWidth = now ? 3 : 1.5; ctx.stroke();
    ctx.font = `bold ${now ? 17 : 15}px Pretendard, "Noto Sans KR", sans-serif`;
    const tw = ctx.measureText(w.id).width, bw = tw + (now ? 14 : 10), bh = now ? 24 : 20;
    const lx = X + r + 5 + bw > canvas.width ? X - r - 5 - bw : X + r + 5;
    // 지점을 떠나는 로봇 점이 이름표를 가리지 않도록 위로 올린다.
    const [rx, ry] = position ? px(...position, v) : [Infinity, Infinity];
    const ly = rx >= lx - 10 && rx <= lx + bw + 10 && Math.abs(ry - Y) < bh / 2 + 10
      ? Y + (Y > bh + 14 ? -1 : 1) * (bh + 10) : Y;
    ctx.fillStyle = now ? '#7628b8' : 'rgba(255,255,255,0.92)'; ctx.strokeStyle = now ? '#7628b8' : home ? '#475569' : '#cbd5e1'; ctx.lineWidth = 1.2;
    roundRect(lx, ly - bh / 2, bw, bh, 6); ctx.fill(); ctx.stroke();
    ctx.fillStyle = now ? '#fff' : '#334155'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    ctx.fillText(w.id, lx + bw / 2, ly + 0.5);
  }
  // 로봇(MOCK 위치)은 맨 위에 — 지점에 서 있어도 보이게 (이름표는 옆이라 가리지 않음)
  $('#lg-robot').hidden = !position;
  const mock = a.source === 'MOCK' && S.config.run_mode === 'MOCK';
  $('#lg-robot').lastChild.nodeValue = '로봇';
  if (position) {
    S.robotSeen = true;   // 위치를 주던 A 가 잠시 빼면 '미연동'이 아니라 '미확인'
    const [x, y] = position, [X, Y] = px(x, y, v);
    ctx.beginPath(); ctx.arc(X, Y, 15, 0, Math.PI * 2); ctx.fillStyle = 'rgba(37,99,235,.17)'; ctx.fill();
    ctx.beginPath(); ctx.arc(X, Y, 8, 0, Math.PI * 2); ctx.fillStyle = '#2563eb'; ctx.fill();
    ctx.strokeStyle = '#fff'; ctx.lineWidth = 3; ctx.stroke();
    $('#robot-text').textContent = `${mock ? 'MOCK 예상 위치' : a.source === 'SIM' ? 'SIM 위치' : '위치'} x ${x.toFixed(2)} y ${y.toFixed(2)}`;
  } else if (remaining) $('#robot-text').textContent = 'MOCK 예상 위치 미확인';
  else $('#robot-text').textContent = a.recovery_required ? '로봇 위치 미확인 — A 재시작·정지 뒤 위치 없음 (HOME으로 가정하지 않음)'
    : S.robotSeen ? '로봇 위치 미확인 — A가 지금 위치를 주지 않음 (HOME으로 가정하지 않음)' : '실제 위치 미연동 — 목표만 표시';
}
function roundRect(x, y, w, h, r) {
  ctx.beginPath(); ctx.moveTo(x + r, y); ctx.arcTo(x + w, y, x + w, y + h, r); ctx.arcTo(x + w, y + h, x, y + h, r);
  ctx.arcTo(x, y + h, x, y, r); ctx.arcTo(x, y, x + w, y, r); ctx.closePath();
}

// ------------------------------------------------------------------ 요청
// 주문 등록 (PR #34): 누를 때 주문 고유값(intent_id)을 만들어 이 탭에 보관한다. 응답을 못 받으면 같은 값으로
// '같은 요청 확인'을 다시 보내므로 E·A에 주문이 두 번 생기지 않는다. 접수가 확인되면 '새 주문 작성'으로 새로 시작.
const ORDER = { intent: null, sending: false, received: false, key: '' };
function orderFormState() {
  const form = $('#job-form'), { pickup, dropoff } = form.elements, submit = form.querySelector('[type=submit]');
  const locked = S.orderBlocked || !S.config;
  pickup.disabled = dropoff.disabled = locked || (!!ORDER.intent && !ORDER.received);
  submit.disabled = locked || ORDER.sending || ORDER.received;
  submit.textContent = ORDER.received ? '요청 기록됨' : ORDER.intent ? '같은 요청 확인' : '주문 등록';
  $('#new-job').hidden = !ORDER.received;
}
function orderReset() { ORDER.intent = null; ORDER.received = false; orderFormState(); }
function setupJobForm() {
  const form = $('#job-form');
  ORDER.key = `moveit.pendingOrder.${S.config.run_mode}`;
  try { ORDER.intent = JSON.parse(sessionStorage.getItem(ORDER.key) || 'null'); }
  catch { ORDER.intent = null; msg('이전 주문 기록을 읽을 수 없습니다. 브라우저의 사이트 저장 권한을 확인해 주세요.', false); }
  if (ORDER.intent) { form.elements.pickup.value = ORDER.intent.pickup; form.elements.dropoff.value = ORDER.intent.dropoff;
    msg('응답을 받지 못한 주문이 있습니다. 같은 요청 확인을 눌러 주세요 (두 번 등록되지 않습니다).', false, true); }
  $('#new-job').onclick = orderReset;
  form.onchange = () => { if (ORDER.received) orderReset(); };
  form.onsubmit = async (e) => {
    e.preventDefault();
    if (ORDER.sending || ORDER.received || S.orderBlocked) return;
    ORDER.sending = true;
    try {
      if (!ORDER.intent) {   // getRandomValues 는 로봇의 http LAN 주소에서도 동작한다
        const id = Array.from(crypto.getRandomValues(new Uint8Array(16)), (v) => v.toString(16).padStart(2, '0')).join('');
        ORDER.intent = { intent_id: id, pickup: form.elements.pickup.value, dropoff: form.elements.dropoff.value };
      }
      try { sessionStorage.setItem(ORDER.key, JSON.stringify(ORDER.intent)); } catch { /* 저장 불가여도 이번 요청은 보낸다 */ }
      orderFormState();
      const r = await api('/api/job-requests', { method: 'POST', body: JSON.stringify({ ...ORDER.intent, origin: 'pc' }) });
      if (r?.request_id !== `req-${ORDER.intent.intent_id}` || !r.job_id || !KO[r.status]) {
        throw new Error('접수 기록을 확인할 수 없습니다. 같은 요청 확인을 눌러 주세요.');
      }
      ORDER.received = true;
      try { sessionStorage.removeItem(ORDER.key); } catch { /* 무시 */ }
      msg(`관제 접수 #${shortJob(r.job_id)} · ${KO[r.status]}${r.reason ? ` (${reasonKo(r.reason)})` : ''}`, r.status === 'ACCEPTED');
    } catch (err) {
      if (err.status === 422 || err.status === 409) {   // 거부·입력 오류: 새 주문으로 다시 작성
        try { sessionStorage.removeItem(ORDER.key); } catch { /* 무시 */ }
        ORDER.intent = null; ORDER.received = false;
      }
      msg(reasonKo(err.message), false);
    } finally { ORDER.sending = false; orderFormState(); }
  };
  orderFormState();
}
async function controlTrip(release) {
  const a = S.snap?.a_state, hold = a?.control_hold;
  if (S.holding || !S.ws || !S.snap?.a_connected || !a?.auto_dispatch || release !== !!hold) return;
  const body = { mission_id: a.mission_id };
  if (release) {
    const prompt = a.mission_status === 'completed' ? 'HOME 복귀가 끝났습니다. 관제 정지만 해제할까요?'
      : hold.separate_recovery ? '관제 정지만 해제할까요? 현장 복구가 따로 필요합니다.'
      : !a.steps?.length && !a.current_goal ? '주문이 들어오면 자동으로 배차하도록 재개할까요?'
      : '현장 확인을 마쳤나요? 중단한 운행을 재개합니다.';
    if (!hold.can_release || !window.confirm(prompt)) return;
    body.hold_id = hold.hold_id;
  }
  S.controlError = null;
  S.holding = true;
  render();
  try {
    const result = await api('/api/mission/' + (release ? 'release' : 'hold'), {
      method: 'POST', body: JSON.stringify(body), signal: AbortSignal.timeout(6000)
    });
    if (result.outcome !== 'accepted') throw new Error('제어 결과 미확인');
  } catch (error) {
    const action = release ? '정지 해제' : '정지';
    S.controlError = { mission: a.mission_id, wantHold: !release,
      message: error.status === 409 ? `${action} 요청이 거절됐습니다. 최신 운행 상태를 확인하세요.`
        : `${action} 요청 결과를 받지 못했습니다. 현장에서 로봇 상태를 확인하세요.` };
  } finally {
    S.holding = false;
    render();
    if (await refresh(S)) render();
  }
}
$('#hold-btn').onclick = () => controlTrip(false);
$('#release-btn').onclick = () => controlTrip(true);
$('#run-btn').onclick = async () => {
  const a = S.snap && S.snap.a_state; if (!a || !a.mission_id || S.running) return;
  S.running = a.mission_id; render();                                   // 누른 즉시 잠금 (중복 실행 요청 방지)
  try { const r = await api('/api/mission/run', { method: 'POST', body: JSON.stringify({ mission_id: a.mission_id }) });
        if (S.snap?.a_state?.mission_id !== a.mission_id) return;
        // HTTP 200 이어도 outcome 으로 판정 (rejected·owner_busy = 다른 작업이 기체 점유)
        msg(r.outcome === 'accepted' ? `미션 실행 허용됨${r.reason ? ` (${reasonKo(r.reason)})` : ''}` : `미션 실행 거부 (A): ${reasonKo(r.reason)}`, r.outcome === 'accepted'); }
  catch (e) {
    if (S.snap?.a_state?.mission_id !== a.mission_id) return;
    // 응답 유실(504): A 가 실행을 허용했을 수도 있다. 단정하지 않고 상태를 다시 조회해 운행 승인 표시로 안내
    msg(e.status === 504 ? '실행 요청 결과를 받지 못했습니다 — A 상태를 다시 조회합니다. 운행 승인 표시(승인됨/실행 요청 전)가 A 기준입니다.' : reasonKo(e.message)); }
  finally { if (S.running === a.mission_id) S.running = null; await refresh(S); }               // 거절·수락 뒤 상태 다시 조회. 자동 재실행 없음
};
$('#detail-toggle').onclick = () => {
  const d = $('#detail'); d.hidden = !d.hidden;
  $('#detail-toggle').textContent = d.hidden ? '상세 기록' : '상세 기록 닫기';
  render();
};
document.querySelectorAll('[data-fault]').forEach((b) => b.onclick = async () => {
  const body = { drop_next_ack: false, timeout_next: false, not_ready: !(S.snap?.a_state?.ready ?? true) }; body[b.dataset.fault] = true;
  await api('/api/mock/faults', { method: 'POST', body: JSON.stringify(body) });
  document.querySelectorAll('[data-fault]').forEach((x) => x.classList.toggle('armed', x === b));
  msg(`다음 요청 1회에 '${b.textContent}' 적용됨`, true, true);
});
$('#recovery-toggle').onclick = async () => {
  const on = !(S.snap && S.snap.a_state && S.snap.a_state.recovery_required);
  await api('/api/mock/recovery', { method: 'POST', body: JSON.stringify({ required: on }) });
  msg(on ? 'MOCK: A가 복구 확인 중 상태 — 새 인계는 처리되지 않음' : 'MOCK: A 복구 완료 — 대기 중인 요청은 같은 ID로 재전송됩니다', true, true);
};
$('#sensor-auto').onclick = async () => {
  const r = await api('/api/mock/sensors', { method: 'POST', body: JSON.stringify({ auto: !$('#sensor-auto').classList.contains('on') }) });
  $('#sensor-auto').classList.toggle('on', r.auto); $('#sensor-auto').textContent = r.auto ? '자동 변경 켜짐' : '자동 변경 꺼짐';
};
$('#sensor-enabled').onclick = () => api('/api/mock/sensors', { method: 'POST', body: JSON.stringify({ enabled: !slotTiles(S.snap?.a_state) }) });

(async () => {
  while (!S.config) {   // 웹 서버가 늦게 뜨거나 응답이 끊겨도 화면이 멈추지 않게 다시 시도 (PR #34)
    try {
      const c = await api('/api/config', { signal: AbortSignal.timeout(5000) });
      if (!Array.isArray(c.waypoints) || !Array.isArray(c.pickups) || !Array.isArray(c.dropoffs)) throw new Error('지점 설정 형식 오류');
      S.config = c;
    } catch {
      $('#ws-badge').textContent = '웹 설정 다시 연결 중';
      await new Promise((ok) => setTimeout(ok, 2000));
    }
  }
  S.config.waypoints.forEach((w) => { S.wps[w.id] = w; });
  $('#mode-badge').textContent = S.config.run_mode;
  $('#wp-count').textContent = `${S.config.waypoints.length}개 지점`;
  $('#mock-tools').hidden = S.config.run_mode !== 'MOCK';
  if (!$('#mock-tools').hidden) {   // 실제 자동 변경 여부를 물어 표시 (A 결합 MOCK 은 기본 꺼짐 — 가방 넣기/빼기를 센서 버튼으로)
    api('/api/mock/sensors', { method: 'POST', body: '{}' }).then((r) => {
      if (r.auto === null) { $('#sensor-auto').textContent = '자동 변경 (A가 정함)'; $('#sensor-auto').dataset.fixed = '1'; return; }
      $('#sensor-auto').classList.toggle('on', !!r.auto); $('#sensor-auto').textContent = r.auto ? '자동 변경 켜짐' : '자동 변경 꺼짐';
    }).catch(() => { $('#sensor-auto').textContent = '자동 변경 (지원 안 됨)'; });
  }
  $('#map-src').textContent = `지점: ${S.config.waypoint_source || '-'}${S.config.map ? ` · 지도: ${S.config.map.source}` : ''} (화면 표시용, 좌표는 E가 정하지 않음)${S.config.map ? ' · 점선: 지도 빈 공간을 따라 그린 예상 경로 (Nav2 실제 경로와 다를 수 있음)' : ''}`
    + (S.config.cost_revision ? ` · MOCK 시작 지점 ${S.config.start_waypoint} · 비용표 ${S.config.cost_revision}` : '');
  if (S.config.map) loadMap(S.config.map).catch((e) => {
    S.mapFailed = true;
    $('#map-src').textContent += ` · 지도 표시 실패: ${e.message}`;
    if (S.snap) render();
  });
  // 수거·전달 후보는 서버 설정을 따른다 (공항 SIM: 수거 S*, 전달 G*)
  const opts = (ids) => ids.map((id) => `<option title="${esc(S.wps[id]?.role)}">${esc(id)}</option>`).join('');
  const pick = $('#job-form [name=pickup]'), drop = $('#job-form [name=dropoff]');
  pick.innerHTML = opts(S.config.pickups); drop.innerHTML = opts(S.config.dropoffs);
  if (S.config.pickups.includes('S4') && S.config.dropoffs.includes('G8')) { pick.value = 'S4'; drop.value = 'G8'; }
  else { pick.value = S.config.pickups.find((id) => id !== 'HOME') || S.config.pickups[0]; drop.selectedIndex = S.config.dropoffs.length - 1; }
  setupJobForm();
  connect();
})();
