// 무적재 이동 화면의 판단 규칙 (docs/REAL_NAVIGATION_API.md v1). 화면과 시험이 같이 쓴다.
//  - 명령은 ID별로 따로 본다. 다른 ID의 응답은 지금 명령을 바꾸지 않는다
//  - 같은 명령의 낮은 revision 은 무시. 같은 revision 에 내용이 다르거나 UUID 가 바뀌면 '결과 확인 필요'로 잠금
//  - 접수(ACCEPTED)와 이동(NAVIGATING)·도착(ARRIVED)을 구분. REVIEW 는 자동 출발 없음
//  - 404 · 연결 복구만으로 목표가 없다고 단정하지 않는다. 503 은 결과 미확인 → 같은 ID 조회
//  - 통신 상태(comm)는 A의 마지막 주행 상태(r.state)와 따로 둔다
(function (root) {
  const TERMINAL = new Set(['ARRIVED', 'FAILED', 'CANCELED', 'CLOSED_UNCONFIRMED']);
  const CANCELLABLE = new Set(['ACCEPTED', 'NAVIGATING', 'WAITING_OBSTACLE']);
  const STORED_REFUSAL = new Set(['not_ready', 'owner_busy', 'unknown_stop_or_map', 'command_id_conflict', 'retired_command',
    'invalid_id', 'invalid_request']);

  // 끝난 명령인가 (새 이동을 만들 수 있나). 결과를 모르는 명령은 끝나지 않은 것
  function isDone(c) {
    if (!c) return true;
    if (c.lock) return false;                                   // 결과 확인 필요
    if (c.error) return true;                                   // 저장된 거절 · 미접수 종결
    return !!c.r && TERMINAL.has(c.r.state) && c.comm === 'ok';
  }

  function newCommand(prev, waypoint, map, id) {
    if (!isDone(prev)) return null;
    return { id, waypoint, map, r: null, error: null, comm: 'sending', lock: null };
  }

  const same = (a, b) => a.state === b.state && a.goal_uuid === b.goal_uuid && a.waypoint_id === b.waypoint_id
    && a.map_revision === b.map_revision && a.revision === b.revision;

  // A 응답 하나 반영. kind: 'submit' | 'get' | 'cancel', http: 200/404/409/422/503, id: 요청한 명령 ID
  function apply(c, kind, http, body, id) {
    const out = (cmd, note, changed = false) => ({ cmd, note, changed });
    if (!c || id !== c.id) return out(c, `${id} 응답은 지금 명령(${c ? c.id : '없음'})이 아니라 반영하지 않음`);
    body = body || {};
    if (http === 200) {
      if (body.command_id !== c.id) return out(c, `다른 ID(${body.command_id}) 영수증 무시`);
      if (body.waypoint_id !== c.waypoint || body.map_revision !== c.map)
        return out({ ...c, lock: '영수증의 지점·지도가 요청과 다릅니다' }, `${c.id} 영수증 내용 불일치 → 결과 확인 필요`, true);
      if (c.r) {
        if (body.revision < c.r.revision) return out({ ...c, comm: 'ok' }, `${c.id} 낮은 revision(${body.revision}<${c.r.revision}) 무시`);
        if (body.revision === c.r.revision && !same(body, c.r))
          return out({ ...c, lock: `같은 revision(${body.revision})인데 내용이 다릅니다` }, `${c.id} 같은 revision 내용 다름 → 결과 확인 필요`, true);
        if (body.goal_uuid !== c.r.goal_uuid)
          return out({ ...c, lock: '목표 UUID가 바뀌었습니다' }, `${c.id} 목표 UUID 바뀜 → 결과 확인 필요`, true);
        if (body.revision === c.r.revision) return out({ ...c, comm: 'ok' }, '');
      }
      if (c.lock) return out({ ...c, comm: 'ok' }, `${c.id} 결과 확인 필요 상태 유지`);
      return out({ ...c, r: { ...body }, comm: 'ok' }, `${c.id} ${body.state} (r${body.revision})`, true);
    }
    const reason = body.reason || '';
    if (http === 503) return out({ ...c, comm: 'unconfirmed' }, `${c.id} 결과 미확인 (${reason || '응답 없음'}) — 같은 ID 조회`, true);
    if (kind === 'cancel') {                                    // 취소 거절은 원래 이동 영수증을 바꾸지 않는다
      if (reason === 'retired_command') return out({ ...c, error: { http, reason }, comm: 'ok' }, `${c.id} 미접수 종결`, true);
      return out(c, `${c.id} 취소 거절: ${reason || http} — 상태 다시 조회`);
    }
    if (http === 404) {
      if (c.r) return out({ ...c, comm: 'lost' }, `${c.id} ${c.r.state}였던 명령을 A가 찾지 못함(404) — 관제 확인`, true);
      return out({ ...c, comm: 'not_found' }, `${c.id} A 기록 확인 안 됨(404) — 목표가 없다고 단정하지 않음`, true);
    }
    // E가 A에 보내기 전에 확정 거절한 요청은 A에 조회할 영수증이 없다.
    if (kind === 'submit' && http === 409 && !c.r && ['cargo_on_board', 'cargo_unknown'].includes(reason))
      return out({ ...c, error: { http, reason }, comm: 'ok' }, `${c.id} 거절: ${reason}`, true);
    if ((http === 409 || http === 422) && STORED_REFUSAL.has(reason)) {
      if (c.r) return out(c, `${c.id} 이미 접수된 명령 — ${reason} 응답 무시`);
      return out({ ...c, error: { http, reason }, comm: 'ok' }, `${c.id} 거절: ${reason}`, true);
    }
    return out({ ...c, comm: 'unconfirmed' }, `${c.id} 해석할 수 없는 응답(${http} ${reason}) — 결과 미확인`, true);
  }

  // context 는 최신 것만. seq 는 보낸 순번 (늦게 온 조회 응답은 버림)
  function applyContext(prev, seq, ctx, screenMode) {
    if (prev && seq <= prev.seq) return { ctx: prev, note: '늦은 context 무시', mapChanged: false };
    const mapChanged = !!prev && prev.body && prev.body.map_revision !== ctx.map_revision;
    return { ctx: { seq, body: ctx, modeOk: ctx.mode === screenMode }, note: '', mapChanged };
  }

  // 새 이동을 보낼 수 있나 (사유도 같이)
  function canRequest(ctxBody, mine, { conn, sending, modeOk }) {
    if (!conn) return [false, 'offline'];
    if (!ctxBody) return [false, 'no_context'];
    if (!modeOk) return [false, 'mode'];
    if (!isDone(mine)) return [false, 'mine_open'];
    if (sending) return [false, 'sending'];
    if (!ctxBody.current_pose) return [false, 'pose'];
    if (ctxBody.active_command_id) return [false, ctxBody.blocked_reason === 'review' ? 'review' : 'busy'];
    if (ctxBody.ready !== true) return [false, ctxBody.blocked_reason || 'not_ready'];
    return [true, null];
  }

  // 취소 버튼: 그 명령이 A의 활성 명령이고 A가 can_cancel=true 일 때만
  function canCancel(ctxBody, cmd, { conn, canceling, modeOk }) {
    return !!(conn && modeOk && ctxBody && cmd && cmd.r && !canceling && !cmd.lock
      && ctxBody.active_command_id === cmd.id && ctxBody.can_cancel === true && CANCELLABLE.has(cmd.r.state));
  }

  const api = { TERMINAL, CANCELLABLE, isDone, newCommand, apply, applyContext, canRequest, canCancel };
  if (typeof module !== 'undefined') module.exports = api; else root.NavLogic = api;
})(this);
