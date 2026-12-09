"""Join the two Nav2 processes without assuming launch output order or a shared DDS GID."""
import pytest

from plan_ack_trace import summarize


def test_mixed_clients_out_of_order_and_missing_client_take():
    records = [
        "[env-14] PLAN_ACK request_send c1 2 1000000 0 goal1",
        "[env-14] PLAN_ACK reply_take c1 2 4000000 0 -",
        "[env-14] PLAN_ACK request_return c1 2 1100000 0 -",
        "[env-11] PLAN_ACK request_take s1 2 2000000 0 goal1",
        "[env-11] PLAN_ACK reply_send s1 2 2200000 0 -",
        "[env-11] PLAN_ACK reply_return s1 2 2300000 0 -",
        "[env-11] PLAN_ACK request_take cost_table 2 3000000 0 other-goal",
        "[env-14] PLAN_ACK request_send c2 2 9000000 0 goal2",
        "[env-11] PLAN_ACK request_take s2 2 9100000 0 goal2",
        "[env-11] PLAN_ACK reply_send s2 2 9200000 0 -",
        "[env-11] PLAN_ACK reply_return s2 2 9300000 2 -",
    ]
    first, second = summarize(records)
    assert first["goal"] == "goal1" and first["round_trip_ms"] == 3
    assert first["request_write_ms"] == .1
    assert first["request_to_server_ms"] == 1 and first["server_processing_ms"] == .2
    assert first["reply_write_ms"] == .1 and first["reply_to_client_ms"] == 1.8
    assert second["goal"] == "goal2" and second["reply_rc"] == 2
    assert second["round_trip_ms"] is None and second["reply_to_client_ms"] is None


def test_ambiguous_request_and_missing_capture_are_not_assumed_complete():
    assert summarize(["launch started"]) == []
    row, = summarize(["PLAN_ACK request_send client 1 9000 0 goal"])
    assert row["round_trip_ms"] is None and row["reply_rc"] is None
    with pytest.raises(ValueError, match="Ambiguous"):
        summarize(["PLAN_ACK request_take server1 2 1000 0 same",
                   "PLAN_ACK request_take server2 2 1100 0 same"])
