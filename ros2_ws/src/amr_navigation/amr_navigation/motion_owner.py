"""Controller child-action accounting for one isolated D executor."""
import re
from threading import Lock

from action_msgs.msg import GoalStatus


def _valid(value):
    return (isinstance(value, str) and re.fullmatch('[0-9a-f]{32}', value)
            and value != '0' * 32)


class MotionOwner:
    """All child sends must pass through send, and only known results through finish.

    Seal a canceling parent before accepting the cancellation. An uncertain
    send or an unobserved child cannot be considered idle. This ledger does
    not observe external Nav2 controllers.
    """

    def __init__(self):
        self._lock = Lock()
        self._sealed = set()
        self._parents = set()
        self._seen = set()
        self._pending = {}

    def send(self, parent, child, send_async):
        """Reserve and issue once. The sender must only enqueue, never call back inline."""
        with self._lock:
            if (not _valid(parent) or not _valid(child) or parent == child
                    or parent in self._sealed or child in self._seen):
                return False
            self._seen.add(child)
            self._parents.add(parent)
            self._pending[child] = parent
            send_async()
            return True

    def seal(self, parent):
        with self._lock:
            if _valid(parent):
                self._sealed.add(parent)

    def finish(self, parent, child, status):
        with self._lock:
            if (not _valid(parent) or not _valid(child) or self._pending.get(child) != parent
                    or type(status) is not int or status not in (
                        GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                        GoalStatus.STATUS_ABORTED)):
                return False
            del self._pending[child]
            return True

    def idle(self, parent):
        with self._lock:
            return bool(_valid(parent) and parent in self._sealed and parent in self._parents
                        and not self._pending)
