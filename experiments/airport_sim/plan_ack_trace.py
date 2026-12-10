"""Report ComputePathToPose or FollowPath acceptance timings for one instrumented airport launch."""
import argparse
import csv
from pathlib import Path
import sys


def elapsed(start, end):
    if start is None or end is None:
        return None
    return (end[0] - start[0]) / 1e6


def summarize(lines, *, follow=False):
    sends = []
    servers = {}
    events = {}
    for line in lines:
        _, marker, payload = line.partition("FOLLOW_ACK " if follow else "PLAN_ACK ")
        if not marker:
            continue
        event, gid, seq, stamp, rc, goal = payload.split()
        if gid == "-":
            raise ValueError("Missing DDS endpoint identity in planner trace")
        key = gid, int(seq)
        if (event, key) in events:
            raise ValueError(f"Duplicate {event} for {key}; use one launch log at a time")
        events[event, key] = int(stamp), int(rc)
        if event == "request_send":
            sends.append((goal, key))
        if event == "request_take":
            if goal in servers:
                raise ValueError(f"Ambiguous server request for goal {goal}")
            servers[goal] = key

    rows = []
    for goal, client in sorted(sends, key=lambda item: events["request_send", item[1]][0]):
        server = servers.get(goal)
        sent = events["request_send", client]
        taken = events.get(("request_take", server))
        reply = events.get(("reply_send", server))
        returned = events.get(("reply_return", server))
        received = events.get(("reply_take", client))
        rows.append(dict(goal=goal, sequence=client[1], send_ns=sent[0], request_rc=sent[1],
                         request_write_ms=elapsed(sent, events.get(("request_return", client))),
                         request_to_server_ms=elapsed(sent, taken),
                         server_processing_ms=elapsed(taken, reply),
                         reply_write_ms=elapsed(reply, returned),
                         reply_rc=returned[1] if returned else None,
                         reply_to_client_ms=elapsed(reply, received),
                         round_trip_ms=elapsed(sent, received)))
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--follow", action="store_true", help="read the FollowPath capture")
    args = parser.parse_args()
    with args.log.open() as stream:
        rows = summarize(stream, follow=args.follow)
    if not rows:
        parser.exit(1, "No traced action requests from bt_navigator in this launch log\n")
    writer = csv.DictWriter(sys.stdout, fieldnames=rows[0])
    writer.writeheader()
    writer.writerows(rows)
