"""Offline request/echo DDS stages, retaining the complete stationary review."""
import argparse
from collections import Counter
import json
from math import isfinite
from pathlib import Path

from .clock_restart import review
from .peer_clock import report


def _stages(records, elapsed):
    """Join only unique measurements whose three stages reproduce the raw leg."""
    stages = {}
    if not isinstance(records, list):
        return stages
    keys = ('prepare_ms', 'dds_ms', 'callback_ms')
    rows = [r for r in records if isinstance(r, dict) and type(r.get('seq')) is int]
    counts = Counter(r['seq'] for r in rows)
    for item in rows:
        n = item['seq']
        values = [item.get(key) for key in keys]
        if (n not in elapsed or counts[n] != 1 or
                not all(type(v) in (int, float) and abs(v) < 2**63 and isfinite(v) for v in values)):
            continue
        # Preserve negative cross-host differences. Never turn missing DDS
        # timestamps into zero, or substitute a different packet at the peak.
        if abs(sum(values)*1e6 - elapsed[n]) <= 1:
            stages[n] = dict(seq=n, **dict(zip(keys, values)))
    return stages


def _windows(rows, sensors):
    """Partition by PC monotonic callback time, not either host's wall clock."""
    from .field_replay import DEADLINE_NS
    receipts = [r[3] for r in sensors['rows']]
    if not receipts or receipts != sorted(receipts):
        return None
    groups = {'before': [], 'during': [], 'after': []}
    for row in rows:
        when = 'before' if row[6] < receipts[0] else 'after' if row[6] > receipts[-1] else 'during'
        groups[when].append(row)
    return {key: dict(count=len(block),
                      future_at_pc=sum(r[4] < r[3] for r in block),
                      future_at_pi=sum(r[2] < r[1] for r in block),
                      age_ge_180ms_at_pc=sum(r[4]-r[3] >= DEADLINE_NS for r in block),
                      age_ge_150ms_at_pi=sum(r[2]-r[1] >= 150_000_000 for r in block))
            for key, block in groups.items()}


def analyze(clock, sensors, echo):
    """Keep full-trial faults even if the shorter sensor interval looks clean."""
    full = review(clock, sensors, echo)
    result = dict(review=full, diagnostic_only=True, motion_authorized=False,
                  peak_request_stages=None, peak_reply_stages=None, stage_counts=None,
                  pc_receipt_windows=None, peak_exchange=None)
    incompatible = {'boot_mismatch', 'unmatched_session', 'peer_or_domain_mismatch',
                    'unsuitable_record', 'duplicate', 'invalid', 'reversed'}
    if incompatible.intersection(full['issues']):
        return result
    rows = clock['rows']
    peak = report(clock['sent'], rows)['peak_exchange']
    request = _stages(echo.get('request_stages'), {r[0]: r[2]-r[1] for r in rows})
    reply = _stages(clock.get('reply_stages'), {r[0]: r[4]-r[3] for r in rows})
    result.update(peak_exchange=peak, pc_receipt_windows=_windows(rows, sensors),
                  stage_counts=dict(request=len(request), reply=len(reply)))
    if peak:
        result.update(peak_request_stages=request.get(peak['seq']),
                      peak_reply_stages=reply.get(peak['seq']))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('clock', 'sensors', 'echo'):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    try:
        result = analyze(*(json.loads(p.read_text()) for p in (args.clock, args.sensors, args.echo)))
    except (AttributeError, KeyError, OSError, TypeError, ValueError):
        parser.error('expected completed traces from the same stationary trial')
    print(json.dumps(result, allow_nan=False))
    if result['review']['issues']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
