"""Check the single pending input rule without relying on VM scheduling."""
import subprocess
import time

from experiments.command_watchdog import mock_opencr
from experiments.command_watchdog.opencr.test_pty import trial  # noqa: F401


def test_pending_input_locks_session(trial):
    with mock_opencr.MockOpenCR() as board:
        result = subprocess.run(
            [trial, str(board._slave), "backlog"], pass_fds=(board._slave,),
            capture_output=True, timeout=5, check=True, text=True)
        assert result.stdout.strip() == "overrun locked"
        time.sleep(.04)
        assert board.commands
        assert all((v, w) == (0, 0) for _, v, w in board.commands)
