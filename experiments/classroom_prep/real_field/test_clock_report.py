"""Synthetic, offline pairs of direct_clock.py summaries."""

import json

import pytest

from .clock_report import anomalies, assess


@pytest.fixture
def pair():
    counts = dict(got=240, duplicate=0, reverse=0, gap_ge_200ms=0, negative_age=0)
    source = dict(counts, mode="source", sent=240, lat_ms=[5, 15, 21, 39, 49],
                  common_offset_ms=[-47.838, -43.68], correctly_ordered_future=240)
    echo = dict(counts, mode="echo", sent=0, negative_age=240,
                lat_ms=[-43.68, -37.6, -29.61, -18.93, -8.22])
    return source, echo


def test_negative_age_with_no_loss(pair):
    report = assess(*pair)
    assert report["future"] == report["correctly_ordered_future"] == 240
    assert report["expired"] is False
    assert report["common_offset_ms"] == [-47.838, -43.68]
    assert report["dropped"] == {"echo": 0, "source": 0}
    json.dumps(report, allow_nan=False)
    assert anomalies(*pair) == ['future']


def test_clock_failure_and_clean_run(pair):
    source, echo = pair
    source['correctly_ordered_future'] = 0
    source['common_offset_ms'] = [-1, 2]
    echo.update(negative_age=0, lat_ms=[1, 2, 3, 4, 6])
    assert not anomalies(source, echo)
    assert anomalies(source, echo | {'lat_ms': [-1, 2, 3, 4, 6]}) == ['future']
    echo.update(gap_ge_200ms=1, lat_ms=[1, 2, 3, 4, 150])
    assert anomalies(source, echo) == ['expired', 'gap_ge_200ms']


@pytest.mark.parametrize("age,expired", [(0, False), (149.99, False), (150, True)])
def test_expiry_uses_incoming_age_only(pair, age, expired):
    source, echo = pair
    source.update(lat_ms=[0, 80, 160, 175, 250], correctly_ordered_future=0)
    echo.update(negative_age=0, lat_ms=[0, 0, 0, 0, age], gap_ge_200ms=1)
    report = assess(source, echo)
    assert report["future"] == 0
    assert report["expired"] is expired
    assert report["gap_ge_200ms"] == {"echo": 1, "source": 0}


def test_unique_counts_distinguish_outbound_and_return_loss(pair):
    source, echo = pair
    source.update(got=230, correctly_ordered_future=230, duplicate=5)
    echo.update(got=237, negative_age=237, duplicate=2, reverse=1)
    report = assess(source, echo)
    assert report["dropped"] == {"echo": 3, "source": 7}
    assert report["duplicate"] == {"echo": 2, "source": 5}
    assert report["reverse"] == {"echo": 1, "source": 0}


def test_no_common_offset(pair):
    source, echo = pair
    source["common_offset_ms"] = [-42, -44]
    report = assess(source, echo)
    assert report["common_offset_ms"] is None
    assert report["diagnostics"]


def test_missing_observations(pair):
    source, echo = pair
    source.update(got=0, correctly_ordered_future=0, common_offset_ms=None)
    echo.update(got=0, negative_age=0, lat_ms=[])
    report = assess(source, echo)
    assert report["expired"] is None
    assert report["common_offset_ms"] is None
    assert report["dropped"]["echo"] == 240
    assert report["diagnostics"]


@pytest.mark.parametrize("bad", [{"mode": "echo"}, {"sent": 230}, {"duplicate": False},
                                 {"common_offset_ms": [1, float("inf")]}])
def test_reject_bad_summary(pair, bad):
    source, echo = pair
    with pytest.raises(ValueError):
        assess(source | bad, echo)
