"""Read-only handoff reminder for the monitored MOCK/SIM gateway."""

from uuid import uuid4

from logistics_msgs.msg import TaskStep


class UnloadingAlerts:
    """Measure uninterrupted occupancy on the server, never on a browser clock."""

    def __init__(self):
        self.reset()

    def reset(self):
        self._key = None
        self._since = None
        self._event = None

    def observe(self, state, matches, previous, now, sample):
        # Examine every pair, including faults that clear between HTTP polls.
        if (not state.waiting or state.recovery_required or not matches or not state.attempt_id
                or state.steps[state.current].kind != TaskStep.DROPOFF
                or state.target_slot() is None):
            self.reset()
            return
        key = (state.mission_id, state.current, state.attempt_id)
        if (key != self._key or previous is None or not 0 <= now - previous < 1
                or sample < previous):
            self.reset()
            self._key = key
            self._since = now  # never backdate the first observation

    def current(self, state, slots, sample, *, record=False):
        if (not slots or self._key is None or sample is None or not state.waiting
                or not slots['observed_after_arrival'] or slots['alarm'] or not slots['dispatch_ready']
                or self._key != (state.mission_id, state.current, state.attempt_id)):
            return None
        elapsed = int(sample - self._since)
        if elapsed < 30:
            return None
        level = 'control' if elapsed >= 60 else 'staff'
        if record and (not self._event or self._event['level'] != level):
            self._event = self._record(state.db, level)
        if not self._event or self._event['level'] != level:
            return None
        return {**self._event, 'elapsed_sec': elapsed, 'target_slot': slots['target_slot'],
                'waypoint_id': state.steps[state.current].waypoint_id}

    def _record(self, db, level):
        # The same attempt may be reconciled after restart. Reuse the durable
        # notification ID without carrying downtime into the occupancy clock.
        with db:
            db.execute("""CREATE TABLE IF NOT EXISTS unloading_alerts (
                mission_id TEXT NOT NULL, step_id TEXT NOT NULL, attempt_id TEXT NOT NULL,
                level TEXT NOT NULL, alert_id TEXT NOT NULL,
                PRIMARY KEY (mission_id, step_id, attempt_id, level))""")
            db.execute("""INSERT INTO unloading_alerts VALUES (?, ?, ?, ?, ?)
                          ON CONFLICT DO NOTHING""", (*self._key, level, uuid4().hex))
            alert_id, = db.execute("""SELECT alert_id FROM unloading_alerts
                WHERE mission_id=? AND step_id=? AND attempt_id=? AND level=?""",
                                   (*self._key, level)).fetchone()
        mission, step, attempt = self._key
        return {'mission_id': mission, 'step_id': step, 'attempt_id': attempt,
                'level': level, 'alert_id': alert_id}
