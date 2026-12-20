"""Bind a logistics run to one durable, A-owned robot reservation."""
from threading import Lock
from uuid import uuid4


class LogisticsOwner:
    """One per logistics session sharing NavigationCommands with the HTTP API.

    A repeat from this instance keeps its claim. A new process or another
    session with the same mission ID cannot inherit it by guessing the ID.
    """

    def __init__(self, commands, mission_id):
        if not isinstance(mission_id, str) or not mission_id.strip():
            raise ValueError('missing mission ID')
        self._commands = commands
        self._mission_id = mission_id
        self._lock = Lock()
        self._token = None

    def held(self):
        with self._lock:
            return self._owns_claim()

    def can_advance(self):
        """Holding a reservation alone never authorizes the next step."""
        with self._lock:
            return self._commands.logistics_ready(self._token)

    def _owns_claim(self):
        claim = self._commands.logistics_claim()
        return claim is not None and claim['token'] == self._token

    def run(self, authorize):
        """Commit the claim before approval. An exception is an uncertain result."""
        with self._lock:
            fresh = self._token is None
            if fresh:
                token = uuid4().hex
                reason = self._commands.claim_logistics(self._mission_id, token)
                if reason:
                    return {'outcome': 'rejected', 'reason': reason}
                self._token = token
            elif not self._owns_claim():
                return {'outcome': 'rejected', 'reason': 'owner_busy'}
            if not self._commands.logistics_ready(self._token):
                return {'outcome': 'rejected', 'reason': 'not_ready'}
            result = authorize()
            if fresh and result.get('outcome') == 'rejected':
                self._release()
            return result

    def _release(self):
        if self._token is None or not self._commands.release_logistics(self._token):
            return False
        self._token = None
        return True

    def complete(self):
        """Call only after the manager confirms the final HOME completion."""
        with self._lock:
            return self._commands.logistics_ready(self._token) and self._release()
