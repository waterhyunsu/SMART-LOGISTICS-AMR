"""운행 기록 (경고·정지·복구·도착 타임라인).

E가 A 상태(0.2초 조회)를 보고 '바뀐 순간'만 SQLite에 남긴다. 상태를 확정하거나 추측하지 않는다 —
A가 준 값의 변화만 쉬운 말로 적는다. 정지·거부의 정확한 이유는 A가 사유를 줘야 알 수 있다.
"""
from .db import Database, now

SCHEMA = """
CREATE TABLE IF NOT EXISTS state_events (
    id          INTEGER PRIMARY KEY AUTOINCREMENT,
    t           TEXT NOT NULL,
    mission_id  TEXT,
    code        TEXT NOT NULL,      -- 기계용 분류 (화면 판단에 씀): recovery_slot, recovery_home, slot_alarm ...
    level       TEXT NOT NULL,      -- ok / info / warn / bad
    text        TEXT NOT NULL,      -- 현장 문구
    detail      TEXT                -- A 원본 값 요약
);
CREATE INDEX IF NOT EXISTS idx_state_events_t ON state_events(t);
"""


def _slots_text(a: dict) -> tuple[list[int], list[int]]:
    """(배정과 다른 칸, 센서 미확인 칸). 칸 번호는 1부터."""
    b = a.get("bag_slots") or {}
    occ, jobs = b.get("occupied") or [], b.get("jobs") or []
    differs, unknown = [], []
    for i, o in enumerate(occ):
        job = jobs[i] if i < len(jobs) else None
        if o is None:
            unknown.append(i + 1)
        elif o != (job is not None):
            differs.append(i + 1)
    return differs, unknown


def _nums(ns: list[int]) -> str:
    return "·".join(f"{n}번" for n in ns)


class Timeline:
    def __init__(self, db: Database):
        self.db = db
        for stmt in filter(str.strip, SCHEMA.split(";")):
            db.execute(stmt)
        self.conn: bool | None = None   # 직전 관측의 A 연결 여부 (None = 아직 관측 전)
        # 비교 기준 = 마지막으로 A와 연결돼 있던 때의 관측. A가 끊겼다 돌아오면 끊기기 전과 비교한다
        # (그래야 '돌아와 보니 정지 중'도 정지 시작으로 남는다). E가 켜진 뒤 첫 연결 관측은 기록 없이 기준으로만 쓴다.
        self.base: dict | None = None
        self.open: set[str] = set()     # 시작을 기록한 것 — 해제·복구는 시작을 적은 것만 적는다 (짝 없는 '다시 받음' 방지)

    def _add(self, mission_id, code, level, text, detail=""):
        self.db.execute("INSERT INTO state_events (t, mission_id, code, level, text, detail) VALUES (?,?,?,?,?,?)",
                        (now(), mission_id, code, level, text, detail))

    def recent(self, limit=40) -> list[dict]:
        return self.db.all("SELECT * FROM state_events ORDER BY id DESC LIMIT ?", (limit,))

    def every(self) -> list[dict]:
        return self.db.all("SELECT * FROM state_events ORDER BY id")

    @staticmethod
    def _view(snap: dict) -> dict:
        a = snap.get("a_state") or {}
        if not snap.get("a_connected"):
            return {"conn": False}
        goal = a.get("current_goal") or {}
        differs, unknown = _slots_text(a)
        b = a.get("bag_slots") or {}
        steps = a.get("steps") or []
        step = next((s for s in steps if s.get("step_id") == goal.get("step_id")), None)
        return {
            "conn": True, "mission": a.get("mission_id"), "status": a.get("mission_status"),
            "recovery": bool(a.get("recovery_required")), "resume": a.get("bag_resume"),
            "alarm": bool(b.get("alarm")), "differs": differs, "unknown": unknown,
            "wp": goal.get("waypoint_id"), "step": goal.get("step_id"), "kind": (step or {}).get("kind"),
            "job": (step or {}).get("job_id"),
            "arrived": bool(a.get("waiting_confirmation")), "plan": a.get("plan_status"),
            # HOME 복귀 중: A가 HOME 목표를 주거나(단계 없음), 모든 적재·하역이 끝난 뒤
            "home": (goal.get("waypoint_id") == "HOME" and not goal.get("step_id"))
                    or (bool(steps) and all(s.get("status") == "completed" for s in steps)),
        }

    def observe(self, snap: dict) -> bool:
        """직전과 달라진 것만 기록. 기록했으면 True."""
        cur = self._view(snap)
        n0 = self.db.one("SELECT COUNT(*) AS n FROM state_events")["n"]
        m = cur.get("mission") or (self.base or {}).get("mission")
        if self.conn is not None and self.conn != cur["conn"]:
            if not cur["conn"]:
                self._add(m, "a_offline", "bad", "A 응답 없음 (로봇 관리 서버)")
                self.open.add("offline")
            elif "offline" in self.open:
                self._add(m, "a_online", "ok", "A 응답 다시 받음")
                self.open.discard("offline")
        self.conn = cur["conn"]
        if not cur["conn"]:
            return self._changed(n0)
        prev, self.base = self.base, cur
        if prev is None:
            return self._changed(n0)

        at = f"{cur['wp']} " if cur["wp"] else ""
        # 복구(주행 정지) 시작·해제 — 어떤 정지인지 A 값으로 나눠 적는다
        if cur["recovery"] and not prev["recovery"]:
            if cur["resume"]:
                slots = cur["resume"].get("slots") or []
                self._add(m, "recovery_bag", "bad", f"{at}이동 중 {_nums(slots)} 칸 가방 이탈 · 주행 정지", "bag_resume")
            elif cur["alarm"] and (cur["differs"] or cur["unknown"]):
                what = (f"{_nums(cur['unknown'])} 칸 센서 신호 없음" if cur["unknown"] and not cur["differs"]
                        else f"{_nums(cur['differs'])} 칸 상태가 배정과 다름")
                self._add(m, "recovery_slot", "bad", f"{at}주행 정지 · {what}", "bag alarm")
            elif cur["home"]:
                self._add(m, "recovery_home", "bad", "HOME 복귀 중 정지 · A 복구 필요 (주행 실패 등)", cur["status"] or "")
            else:
                self._add(m, "recovery", "warn", f"{at}A 복구 확인 시작 (이동 결과 미확정)", cur["status"] or "")
            self.open.add("recovery")
        elif prev["recovery"] and not cur["recovery"] and "recovery" in self.open:
            self._add(m, "recovery_end", "ok", "A 복구 해제", cur["status"] or "")
            self.open.discard("recovery")

        # 칸 경보 (주행 정지와 별개로, 이동 중·도착 후 경보)
        if cur["alarm"] and not prev["alarm"] and not (cur["recovery"] and not prev["recovery"]):
            where = f"{cur['wp']} 이동 중" if cur["wp"] and not cur["arrived"] else f"{cur['wp']} 도착 후" if cur["wp"] else "출발 전"
            what = f"{_nums(cur['differs'])} 칸 상태가 배정과 다름" if cur["differs"] else "칸 경보 (센서 확인 필요)"
            self._add(m, "slot_alarm", "warn", f"{where} · {what}", "bag alarm")
        if cur["alarm"] and not prev["alarm"]:
            self.open.add("alarm")      # 정지와 함께 시작한 경보도 해제를 적는다
        elif prev["alarm"] and not cur["alarm"] and "alarm" in self.open:
            self._add(m, "slot_alarm_end", "ok", "칸 경보 해제 (배정과 같아짐)")
            self.open.discard("alarm")
        if cur["unknown"] and not prev["unknown"]:
            self._add(m, "sensor_unknown", "warn", f"{_nums(cur['unknown'])} 칸 센서 신호 없음")
            self.open.add("unknown")
        elif prev["unknown"] and not cur["unknown"] and "unknown" in self.open:
            self._add(m, "sensor_ok", "ok", "센서 신호 다시 받음")
            self.open.discard("unknown")

        # 도착 · 완료
        if cur["arrived"] and not (prev["arrived"] and prev["step"] == cur["step"]) and cur["step"]:
            kind = {"PICKUP": "적재", "DROPOFF": "하역"}.get(cur["kind"], "인계")
            job = f" (#{str(cur['job'] or '').replace('JOB-', '')[-4:]})" if cur["job"] else ""
            self._add(m, "arrived", "info", f"{cur['wp']} 도착 · {kind} 대기{job}")
        if cur["status"] == "completed" and prev["status"] != "completed":
            self._add(m, "completed", "ok", "HOME 도착 · 운행 완료")
        if cur["plan"] in ("rejected", "timeout", "failed") and prev["plan"] != cur["plan"]:
            self._add(m, "plan_" + cur["plan"], "bad", {"rejected": "경로 계획 거부됨", "timeout": "경로 계획 시간 초과",
                                                      "failed": "경로 계획 실패"}[cur["plan"]])
        return self._changed(n0)

    def _changed(self, n0) -> bool:
        return self.db.one("SELECT COUNT(*) AS n FROM state_events")["n"] != n0
