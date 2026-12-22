"""Summarize one matched source/echo pair from direct_clock.py offline."""

from math import isfinite


def _count(record, key):
    value = record.get(key)
    if type(value) is not int or value < 0:
        raise ValueError(f"invalid {record['mode']}.{key}")
    return value


def _values(record, key, size):
    values = record.get(key)
    if (not isinstance(values, list) or len(values) != size
            or any(type(v) not in (int, float) or not isfinite(v) for v in values)):
        raise ValueError(f"invalid {record['mode']}.{key}")
    return values


def assess(source: dict, echo: dict) -> dict:
    """Use unique receives for loss by leg and the robot's incoming age for expiry.

    The five latency statistics only reveal whether the reported maximum
    reached 150 ms. They cannot recover a count of expired messages.
    """
    for mode, record in (("source", source), ("echo", echo)):
        if not isinstance(record, dict) or record.get("mode") != mode:
            raise ValueError(f"expected {mode} summary")

    sent = _count(source, "sent")
    received = _count(echo, "got")
    returned = _count(source, "got")
    future = _count(echo, "negative_age")
    if not returned <= received <= sent or future > received:
        raise ValueError("inconsistent source/echo counts")

    diagnostics = []
    expired = None
    if received:
        ages = _values(echo, "lat_ms", 5)
        if ages != sorted(ages):
            raise ValueError("unordered echo.lat_ms")
        expired = ages[-1] >= 150
    else:
        diagnostics.append("no_incoming_ages")

    bounds = None
    if returned and source.get("common_offset_ms") is not None:
        lower, upper = _values(source, "common_offset_ms", 2)
        if lower <= upper:
            bounds = [lower, upper]
        else:
            diagnostics.append("empty_offset_intersection")
    else:
        diagnostics.append("no_offset_bounds")

    report = {
        "sent": sent,
        "echo_got": received,
        "source_got": returned,
        "future": future,
        "expired": expired,
        "dropped": {"echo": sent - received, "source": received - returned},
        "common_offset_ms": bounds,
        "diagnostics": diagnostics,
    }
    if "correctly_ordered_future" in source:
        report["correctly_ordered_future"] = _count(source, "correctly_ordered_future")
    for key in ("duplicate", "reverse", "gap_ge_200ms"):
        report[key] = {"echo": _count(echo, key), "source": _count(source, key)}
    return report


def anomalies(source, echo):
    """Offline rejection reasons. Absence of anomalies cannot grant live motion."""
    out = assess(source, echo)
    reasons = set(out['diagnostics'])
    if out['future'] or out.get('correctly_ordered_future') or (
            out['echo_got'] and echo['lat_ms'][0] < 0):
        reasons.add('future')
    if out['expired']:
        reasons.add('expired')
    for key in ('duplicate', 'reverse', 'gap_ge_200ms', 'dropped'):
        if any(out[key].values()):
            reasons.add(key)
    return sorted(reasons)
