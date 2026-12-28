"""Check D evidence independently from the successful web handoffs."""
import json

import pytest


@pytest.mark.parametrize('fault', ['none', 'missing', 'duplicate', 'reused_id', 'wrong_id',
                                   'wrong_goal', 'aborted', 'foreign_result', 'late_cancel',
                                   'no_crash', 'crash'])
def test_reconcile_delivery(tmp_path, fault):
    from verify_unloading import audit

    crash_case = fault in ('crash', 'no_crash')
    result = tmp_path / ('unload-crash.json' if crash_case else 'unload-recovery.json')
    pickup, delivery, home = [c * 32 for c in 'abc']
    result.write_text(json.dumps({'delivery_uuid': delivery,
                                  'restart_mode': 'crash' if fault == 'crash' else 'clean'}))
    lines = []
    for waypoint, gid in [('S4', pickup), ('G8', delivery), ('HOME', home)]:
        lines += [f'[SEND] {gid} → waypoint {waypoint}', f'[RESULT] {gid} → SUCCEEDED']
    if fault == 'missing':
        lines.pop()
    elif fault == 'duplicate':
        lines += lines[-2:]
    elif fault == 'reused_id':
        lines[-2:] = [line.replace(home, pickup) for line in lines[-2:]]
    elif fault == 'wrong_id':
        result.write_text(json.dumps({'delivery_uuid': home}))
    elif fault == 'wrong_goal':
        lines[2] = lines[2].replace('G8', 'G7')
    elif fault == 'aborted':
        lines[3] = lines[3].replace('SUCCEEDED', 'ABORTED')
    elif fault == 'foreign_result':
        lines[-1] = lines[-1].replace(home, pickup)
    elif fault == 'late_cancel':
        lines.append(f'[CANCEL] {home} 취소 요청')
    result.with_suffix('.d.log').write_text('\n'.join(lines))
    if fault in ('none', 'crash'):
        audit(result)
    else:
        with pytest.raises(ValueError):
            audit(result)
