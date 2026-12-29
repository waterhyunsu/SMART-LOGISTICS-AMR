"""Read the prior REAL arrival before the new local owner opens its ledger."""
from contextlib import closing
import fcntl
from pathlib import Path
import re
import sqlite3


def previous_f75(directory, revision) -> str | None:
    """Identify one retained Nav2 status only. Never approve, recover or edit a leg."""
    root = Path(directory)
    path = root / 'owner.db'
    if (type(revision) is not str or not revision.strip() or root.is_symlink()
            or not root.is_dir() or root.stat().st_mode & 0o077 or path.is_symlink()):
        raise ValueError('expected private field ledger and revision')
    if not path.exists():
        return None
    if not path.is_file():
        raise ValueError('expected regular field ledger')
    try:
        with path.open('rb') as source:
            fcntl.flock(source, fcntl.LOCK_SH | fcntl.LOCK_NB)
            with closing(sqlite3.connect(path.resolve().as_uri() + '?mode=ro',
                                         uri=True, timeout=0.)) as db:
                db.execute('BEGIN')
                if db.execute('SELECT identity FROM ledger_identity').fetchall() != [
                        ('REAL/' + revision,)]:
                    raise ValueError('wrong previous field ledger')
                if (db.execute('SELECT 1 FROM logistics_claim LIMIT 1').fetchone()
                        or db.execute('SELECT 1 FROM navigation_commands WHERE slot=1').fetchone()):
                    return None
                # Match NavigationCommands.last_leg(). Never search backwards
                # for an earlier success after a more recent reserved leg.
                row = db.execute("""
                    SELECT goal_uuid, waypoint_id, map_revision, state, accepted, cancel_requested
                    FROM navigation_commands WHERE reason IS NULL ORDER BY rowid DESC LIMIT 1
                """).fetchone()
    except (OSError, sqlite3.Error) as exc:
        raise ValueError('unavailable previous field ledger') from exc
    if (row and row[1:] == ('F75', revision, 'ARRIVED', 1, 0)
            and type(row[0]) is str and re.fullmatch('[0-9a-f]{32}', row[0]) and int(row[0], 16)):
        return row[0]
    return None
