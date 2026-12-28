// node web_control/tests/browser/nav_logic_test.js — 판단 규칙 (예제 13건 v1 형식 + 경합)
const N = require(__dirname + '/../../static/nav_logic.js');
const ex = JSON.parse(require('child_process').execFileSync('python3', ['-c',
  'import sys,json; sys.path.insert(0, sys.argv[1]); from app.navigation import examples_v1; print(json.dumps(examples_v1()))', __dirname + '/../..']));
let pass = 0, fail = 0; const ck = (n, c, d) => { c ? pass++ : fail++; console.log(c ? 'OK  ' : 'FAIL', n, c ? '' : JSON.stringify(d)); };
function play(order) {
  let mine = null;
  for (const i of order) {
    const e = ex[i - 1];
    if (e.kind === 'submit') {
      const q = e.request;
      if (N.isDone(mine) && (!mine || mine.id !== q.command_id)) mine = N.apply(N.newCommand(mine, q.waypoint_id, q.map_revision, q.command_id), 'submit', e.http, e.body, q.command_id).cmd;
      else if (mine && mine.id === q.command_id) mine = N.apply(mine, 'submit', e.http, e.body, q.command_id).cmd;
    } else mine = N.apply(mine, 'get', e.http, e.body, e.command_id).cmd;
  }
  return mine;
}
const s = (m) => m && (m.error ? 'ERR:' + m.error.reason : m.r && m.r.state);
let m = play([1,2,3,4,5,6,7,8,9,10,11,12,13]); ck('13건 순서대로 → A06 REVIEW (A07 반영 안 함)', m.id === 'A06' && s(m) === 'REVIEW', m);
ck('1 → A01 not_ready (409)', s(play([1])) === 'ERR:not_ready');
ck('2 → A02 unknown_stop_or_map', s(play([1, 2])) === 'ERR:unknown_stop_or_map');
ck('3·4 → A03 ACCEPTED r1', play([3, 4]).r.revision === 1);
ck('5 충돌은 A03 영수증 유지', s(play([3, 5])) === 'ACCEPTED');
ck('8 → ARRIVED r2', s(play([3, 8])) === 'ARRIVED');
ck('8 뒤 7 (낮은 revision) → 도착 유지', s(play([3, 8, 7])) === 'ARRIVED');
m = play([3, 8, 9, 3, 8]); ck('A05 뒤 A03 응답들 → A05', m.id === 'A05' && s(m) === 'ACCEPTED', m);
ck('12 뒤 11 → REVIEW 유지', s(play([3, 8, 9, 10, 11, 12, 11])) === 'REVIEW');
// v1 추가 규칙
const base = N.newCommand(null, 'S1', 'm', 'X1');
const r1 = { command_id: 'X1', waypoint_id: 'S1', map_revision: 'm', goal_uuid: 'a'.repeat(32), state: 'ACCEPTED', revision: 1 };
let c = N.apply(base, 'submit', 200, r1, 'X1').cmd;
ck('같은 revision 다른 내용 → 결과 확인 필요 잠금', N.apply(c, 'get', 200, { ...r1, state: 'NAVIGATING' }, 'X1').cmd.lock);
ck('UUID 바뀜 → 잠금', N.apply(c, 'get', 200, { ...r1, revision: 2, goal_uuid: 'b'.repeat(32) }, 'X1').cmd.lock);
ck('지점 다른 영수증 → 잠금', N.apply(c, 'get', 200, { ...r1, revision: 2, waypoint_id: 'HOME' }, 'X1').cmd.lock);
ck('잠긴 명령은 끝나지 않음 (새 요청 불가)', !N.isDone(N.apply(c, 'get', 200, { ...r1, revision: 2, goal_uuid: 'b'.repeat(32) }, 'X1').cmd));
ck('503 → 결과 미확인, 마지막 상태 유지', (() => { const x = N.apply(c, 'get', 503, { reason: 'result_unknown' }, 'X1').cmd; return x.comm === 'unconfirmed' && x.r.state === 'ACCEPTED'; })());
ck('접수 전 404 → not_found (부재 단정 안 함, 끝나지 않음)', (() => { const x = N.apply(base, 'get', 404, { reason: 'unknown_command' }, 'X1').cmd; return x.comm === 'not_found' && !N.isDone(x); })());
ck('접수 뒤 404 → lost', N.apply(c, 'get', 404, { reason: 'unknown_command' }, 'X1').cmd.comm === 'lost');
ck('취소 거절은 영수증 유지', N.apply(c, 'cancel', 409, { reason: 'cancel_unavailable' }, 'X1').cmd === c);
ck('retired → 미접수 종결 (끝남)', N.isDone(N.apply(base, 'get', 409, { reason: 'retired_command' }, 'X1').cmd));
ck('다른 ID 응답 무시', N.apply(c, 'get', 200, { ...r1, command_id: 'X2' }, 'X2').cmd === c);
const ctx = { mode: 'MOCK', map_revision: 'm', waypoints: ['S1', 'HOME'], current_pose: { x_m: 0, y_m: 0, frame_id: 'map' }, ready: true, blocked_reason: null, active_command_id: null, can_cancel: false };
const o = { conn: true, sending: false, modeOk: true };
ck('준비됨 → 요청 가능', N.canRequest(ctx, null, o)[0]);
ck('위치 미확인 → 잠금', N.canRequest({ ...ctx, current_pose: null, ready: false, blocked_reason: 'not_ready' }, null, o)[1] === 'pose');
ck('다른 작업 점유 → 잠금', N.canRequest({ ...ctx, ready: false, blocked_reason: 'owner_busy', active_command_id: 'Z' }, null, o)[1] === 'busy');
ck('연결 끊김 → 잠금', N.canRequest(ctx, null, { ...o, conn: false })[1] === 'offline');
ck('모드 다름 → 잠금', N.canRequest(ctx, null, { ...o, modeOk: false })[1] === 'mode');
ck('내 명령 진행 중 → 잠금', N.canRequest(ctx, c, o)[1] === 'mine_open');
ck('취소: 활성·can_cancel 일 때만', N.canCancel({ ...ctx, active_command_id: 'X1', can_cancel: true }, c, { conn: true, canceling: false, modeOk: true })
  && !N.canCancel({ ...ctx, active_command_id: 'X1', can_cancel: false }, c, { conn: true, canceling: false, modeOk: true })
  && !N.canCancel({ ...ctx, active_command_id: 'Z', can_cancel: true }, c, { conn: true, canceling: false, modeOk: true }));
const a1 = N.applyContext(null, 2, ctx, 'MOCK').ctx; ck('늦은 context 무시', N.applyContext(a1, 1, { ...ctx, ready: false }, 'MOCK').ctx === a1);
ck('지도 바뀜 감지', N.applyContext(a1, 3, { ...ctx, map_revision: 'm2' }, 'MOCK').mapChanged);
console.log(`합계 ${pass + fail} 중 통과 ${pass}`); process.exit(fail ? 1 : 0);
