"""Audit complete paired blocks and apply the preregistered precision rule."""

import csv
import json
import math
import statistics as st
from pathlib import Path
from scipy.stats import t
from rolling import Rolling
from rolling_batch import ARMS
from study import scene


def interval(xs):
    if len(xs) < 2:
        return (None, math.inf)
    return st.mean(xs), float(
        t.ppf(1 - 0.05 / 24, len(xs) - 1) * st.stdev(xs) / math.sqrt(len(xs))
    )


def decision(s, n, failures, time_half, gap_half):
    if n not in (12, 24, 36):
        raise ValueError("not a scheduled look")
    if not failures and (s == 2 or n >= 24) and time_half <= 0.6 and gap_half <= 0.05:
        return "precise"
    return "cap" if n == 36 else "continue"


def audit(file):
    r = json.loads(file.read_text())
    s, k, a = r["scene"], r["seed"], r["arm"]
    assert file.stem == f"S{s}-{a}-{k}" and a in ARMS
    assert s in (2, 8) and r["ack_ms"] == 100
    obj = scene(2, k, 0)[0]
    assert tuple(r["obj"]) == obj and math.dist(r["verified_object"], obj[:2]) < 0.01
    if s == 8:
        assert 2 <= r["requested"] <= r["appeared"] < r["requested"] + 0.25
    else:
        assert r["appeared"] == 0
    log = file.with_suffix(".log").read_text(errors="replace")
    plugin = "::MPPIController" if a == "MPPI" else "::RegulatedPurePursuitController"
    assert (
        "Created global planner plugin GridBased of type nav2_navfn_planner::NavfnPlanner"
        in log
    )
    assert any(
        "Created controller : FollowPath of type" in line and plugin in line
        for line in log.splitlines()
    )
    assert "Detected jump back in time" not in log
    poses = r["samples"]
    assert all(u[0] < v[0] for u, v in zip(poses, poses[1:]))
    gap, closest = min(
        (math.dist((x, y), obj[:2]) - 0.42, ts)
        for ts, x, y in poses
        if ts >= r["appeared"]
    )
    assert abs(gap - r["min_gap"]) < 1e-6
    assert abs(math.dist(poses[-1][1:], (4, 0)) - r["end_error"]) < 1e-6
    assert (
        abs(
            sum(math.dist(u[1:], v[1:]) for u, v in zip(poses, poses[1:])) - r["length"]
        )
        < 1e-6
    )
    policy = Rolling()
    plans = r["plans"]
    assert len(plans) == r["replans"] + 1 and r["changes"] == sum(
        p["applied"] for p in plans
    )
    for p in plans:
        ref = policy.update(p["state"], p["centre"]) if a == "FOT" else None
        assert policy.mode == p["mode"] and bool(ref) == p["applied"]
        expected = [z[:2] for z in ref] if ref else p["raw"]
        assert (
            len(expected) == len(p["used"])
            and max(map(math.dist, expected, p["used"])) < 1e-6
        )
        if p["mode"] == "new":
            assert math.dist(p["state"][:2], p["used"][0]) < 1e-6
    first = next((p for p in plans if p["applied"]), None)
    new = first["t"] if first else None
    seen = next((p["t"] for p in plans if p["centre"] is not None), None)
    return dict(
        scene=s,
        seed=k,
        arm=a,
        sha=r["sha"],
        success=r["status"] == 4 and not r["timeout"],
        status=r["status"],
        timeout=r["timeout"],
        seconds=r["seconds"],
        gap=gap,
        length=r["length"],
        error=r["end_error"],
        recoveries=r["recoveries"],
        appeared=r["appeared"],
        closest=closest,
        observed=seen,
        chosen=new,
        early=new is not None and r["appeared"] <= new < closest,
        premature=new is not None and new < r["appeared"],
        plans=len(plans),
        changes=r["changes"],
        obs_error=math.dist(first["centre"], obj[:2]) if first else None,
        compute_max_ms=max(p["ms"] for p in plans),
        ack_timeout="acknowledge goal request for r3_compare_path" in log,
        rate_warn=log.count("Control loop missed its desired rate"),
        gz_slow_exit="failed to terminate" in log,
        goal_log="Goal succeeded" in log,
    )


def analyze(rows, s, n):
    stage = [r for r in rows if r["scene"] == s and 401 <= r["seed"] < 401 + n]
    pairs = {(r["arm"], r["seed"]): r for r in stage}
    assert len(stage) == len(pairs) == n * 3 and len({r["sha"] for r in stage}) == 1
    times = []
    gaps = []
    for k in range(401, 401 + n):
        m, r, f = [pairs[a, k] for a in ARMS]
        if f["success"] and r["success"]:
            times.append(f["seconds"] - r["seconds"])
        gaps.append(f["gap"] - m["gap"])
    dt, ht = interval(times)
    dg, hg = interval(gaps)
    fail = sum(not r["success"] for r in stage)
    return dict(
        scene=s,
        n=n,
        failures=fail,
        paired_times=len(times),
        time_delta=dt,
        time_half=ht,
        gap_delta=dg,
        gap_half=hg,
        decision=decision(s, n, fail, ht, hg),
    )


def write(name, values):
    with open(name, "w") as f:
        w = csv.DictWriter(f, fieldnames=list(values[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(values)


def report():
    rows = [audit(p) for p in sorted(Path(".").glob("S?-*.json"))]
    assert len({r["sha"] for r in rows}) == 1
    write("trials.csv", rows)
    stats = []
    looks = []
    for s in (2, 8):
        data = [r for r in rows if r["scene"] == s]
        if not data:
            continue
        assert len(data) % 36 == 0
        for n in range(12, len(data) // 3 + 1, 12):
            looks.append(analyze(rows, s, n))
            if 3 * n < len(data):
                assert looks[-1]["decision"] == "continue"
        for a in ARMS:
            runs = [r for r in data if r["arm"] == a]
            ok = [r for r in runs if r["success"]]
            avg = lambda k: st.mean(x[k] for x in ok) if ok else None
            stats.append(
                dict(
                    scene=s,
                    arm=a,
                    n=len(runs),
                    goals=len(ok),
                    seconds=avg("seconds"),
                    length=avg("length"),
                    error=avg("error"),
                    mean_gap=st.mean(x["gap"] for x in runs),
                    worst_gap=min(x["gap"] for x in runs),
                    near=sum(x["gap"] < 0.15 for x in runs),
                    recoveries=sum(x["recoveries"] for x in runs),
                    early=sum(x["early"] for x in runs),
                    chosen=sum(x["chosen"] is not None for x in runs),
                )
            )
    write("summary.csv", stats)
    write("looks.csv", looks)
    print(len(rows), "trials", sum(r["plans"] for r in rows), "paths")
    for look in looks:
        print(look)
    return looks


if __name__ == "__main__":
    report()
