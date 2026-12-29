"""Synthetic field records only. No ROS node, device, or operator input."""
from dataclasses import replace

import pytest

from .test_navigation import TARGETS, initial_observation


def observed(**changes):
    obs = initial_observation(10., 'v', TARGETS['HOME'])
    return replace(obs, brake_verified=None, comm_loss_verified=None, **changes)


def test_stationary_lock_is_not_braking_or_loss_evidence():
    obs = observed()
    assert obs.idle() and obs.live_valid(10., 'v')
    assert obs.stop_blockers() == ('brake_unverified', 'comm_loss_unverified')
    assert not obs.valid(10., 'v')


@pytest.fixture
def reviewed():
    from .stop_policy import DriveConfig, StopEvidence

    drive = DriveConfig('robot-A', 'a' * 64, 'b' * 64, 'c' * 64)
    evidence = StopEvidence(drive, 'REAL', brake_report='d' * 64,
                            command_loss_report='e' * 64, board_loss_report='f' * 64,
                            reconnect_report='1' * 64)
    return drive, evidence


def test_reviewed_evidence_is_reusable_without_changing_observations(reviewed):
    drive, evidence = reviewed
    for now in (10., 500.):
        obs = replace(observed(), stamp=now).with_stop_evidence(drive, evidence)
        assert obs.brake_verified is None and obs.comm_loss_verified is None
        assert not obs.stop_blockers() and obs.valid(now, 'v')
        assert not obs.valid(now + 1, 'v')
        assert not replace(obs, stopped=False).idle()
        assert not obs.with_stop_evidence(None, None).valid(now, 'v')


@pytest.mark.parametrize('change', [
    {'robot_id': 'other'}, {'host_sha256': '5' * 64},  # v5 vs #69
    {'opencr_sha256': '4' * 64}, {'motor_config_sha256': '3' * 64},
])
def test_other_drive_never_qualifies(reviewed, change):
    drive, evidence = reviewed
    obs = observed().with_stop_evidence(replace(drive, **change), evidence)
    assert obs.stop_blockers() == ('drive_mismatch',)
    assert not obs.valid(10., 'v')


@pytest.mark.parametrize('change, reason', [
    ({'environment': 'BENCH'}, 'non_real_stop_evidence'),
    ({'brake_report': 'lock_reports=8/8'}, 'brake_unverified'),
    ({'brake_report': True}, 'brake_unverified'),
    ({'command_loss_report': None}, 'comm_loss_unverified'),
    ({'board_loss_report': ''}, 'comm_loss_unverified'),
    ({'reconnect_report': 'unknown'}, 'comm_loss_unverified'),
])
def test_partial_record_explains_what_is_missing(reviewed, change, reason):
    drive, evidence = reviewed
    obs = observed().with_stop_evidence(drive, replace(evidence, **change))
    assert obs.stop_blockers() == (reason,)
    assert not obs.valid(10., 'v')


@pytest.mark.parametrize('change', [
    {'brake_verified': False}, {'comm_loss_verified': False}, {'brake_verified': 1},
    {'clock_ok': False}, {'continuous_ready': False}, {'raw_near_hits': 1},
    {'hw_ready': False}, {'supervised': False}, {'localized': False},
])
def test_old_record_never_overrides_a_veto(reviewed, change):
    obs = replace(observed(), **change).with_stop_evidence(*reviewed)
    assert not obs.valid(10., 'v')


def test_missing_current_drive_or_two_blank_configs_never_match(reviewed):
    drive, evidence = reviewed
    unknown = replace(drive, host_sha256='')
    for current in (unknown, None):
        obs = observed().with_stop_evidence(current, replace(evidence, drive=unknown))
        assert obs.stop_blockers() == ('drive_unverified',)
        assert not obs.valid(10., 'v')
