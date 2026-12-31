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


@pytest.fixture
def reports(tmp_path):
    from hashlib import sha256

    paths, hashes = {}, {}
    for key in ('brake_report', 'command_loss_report', 'board_loss_report', 'reconnect_report'):
        data = b'unit-test\x00' + key.encode() + b'\r\n'
        paths[key] = tmp_path / key
        paths[key].write_bytes(data)
        hashes[key] = sha256(data).hexdigest()
    return paths, hashes


@pytest.mark.parametrize('combined', [False, True])
def test_reviewed_files_are_checked_by_case(reviewed, reports, combined):
    from .stop_policy import reviewed_stop_evidence

    drive, example = reviewed
    paths, hashes = reports
    if combined:
        paths = dict.fromkeys(paths, str(paths['brake_report']))
        hashes = dict.fromkeys(hashes, hashes['brake_report'])
    result = reviewed_stop_evidence(drive, approved_sha256=hashes, report_paths=paths)
    assert result == replace(example, **hashes)
    assert not observed().with_stop_evidence(drive, result).stop_blockers()


@pytest.mark.parametrize('by_case', [False, True])
def test_shared_report_is_read_once_per_review(reviewed, reports, monkeypatch, by_case):
    from . import stop_policy

    drive, example = reviewed
    paths, hashes = reports
    report = paths['brake_report']
    sources = dict.fromkeys(paths, str(report)) if by_case else report
    approved = dict.fromkeys(hashes, hashes['brake_report'])
    reads = []
    digest = stop_policy.file_digest

    def count_reads(stream, algorithm):
        reads.append(stream.name)
        return digest(stream, algorithm)

    monkeypatch.setattr(stop_policy, 'file_digest', count_reads)
    result = stop_policy.reviewed_stop_evidence(
        drive, approved_sha256=approved, report_paths=sources)
    assert result == replace(example, **approved)
    assert reads == [str(report)]
    report.write_bytes(b'changed')
    with pytest.raises(ValueError, match='changed brake_report'):
        stop_policy.reviewed_stop_evidence(drive, approved_sha256=approved, report_paths=sources)


@pytest.mark.parametrize('missing', [False, True])
def test_shared_file_still_requires_every_reviewed_case(reviewed, reports, missing):
    from .stop_policy import reviewed_stop_evidence

    drive, _ = reviewed
    paths, hashes = reports
    approved = dict.fromkeys(hashes, hashes['brake_report'])
    if missing:
        del approved['reconnect_report']
    else:
        approved['reconnect_report'] = hashes['reconnect_report']
    with pytest.raises(ValueError, match='reconnect_report'):
        reviewed_stop_evidence(
            drive, approved_sha256=approved, report_paths=str(paths['brake_report']))


@pytest.mark.parametrize('problem', [
    'incomplete_drive', 'missing_hash', 'missing_path', 'unknown_case', 'wrong_case',
    'invalid_hash', 'invalid_path', 'changed', 'removed', 'empty', 'directory',
])
def test_reviewed_files_reject_incomplete_or_changed_inputs(reviewed, reports, problem):
    from hashlib import sha256
    from .stop_policy import reviewed_stop_evidence

    drive, _ = reviewed
    paths, hashes = reports
    if problem == 'incomplete_drive':
        drive = replace(drive, host_sha256='')
    elif problem == 'missing_hash':
        del hashes['board_loss_report']
    elif problem == 'missing_path':
        del paths['reconnect_report']
    elif problem == 'unknown_case':
        hashes['other'] = hashes['brake_report']
        paths['other'] = paths['brake_report']
    elif problem == 'wrong_case':
        paths['command_loss_report'] = paths['board_loss_report']
    elif problem == 'invalid_hash':
        hashes['reconnect_report'] = True
    elif problem == 'invalid_path':
        paths['board_loss_report'] = None
    elif problem == 'changed':
        paths['reconnect_report'].write_bytes(b'changed')
    elif problem == 'removed':
        paths['brake_report'].unlink()
    elif problem == 'empty':
        paths['board_loss_report'].write_bytes(b'')
        hashes['board_loss_report'] = sha256(b'').hexdigest()
    elif problem == 'directory':
        paths['brake_report'] = paths['brake_report'].parent
    with pytest.raises(ValueError):
        reviewed_stop_evidence(drive, approved_sha256=hashes, report_paths=paths)


@pytest.mark.parametrize('binary, profile', [
    (None, '2' * 64), ('1' * 64, None), ('1' * 64, '1' * 64),
    ('invalid', '2' * 64), ('1' * 64, True), ('', ''),
])
def test_post_filter_requires_distinct_binary_and_profile(reviewed, binary, profile):
    drive, evidence = reviewed
    incomplete = replace(drive, post_filter_sha256=binary, body_profile_sha256=profile)
    assert not incomplete.complete()
    obs = observed().with_stop_evidence(incomplete, replace(evidence, drive=incomplete))
    assert obs.stop_blockers() == ('drive_unverified',)


def test_post_filter_evidence_is_bound_to_exact_pair(reviewed, reports):
    from .stop_policy import reviewed_stop_evidence

    base, unfiltered = reviewed
    drive = replace(base, post_filter_sha256='1' * 64, body_profile_sha256='2' * 64)
    paths, hashes = reports
    filtered = reviewed_stop_evidence(drive, approved_sha256=hashes, report_paths=paths)
    assert not observed().with_stop_evidence(drive, filtered).stop_blockers()
    assert observed().with_stop_evidence(drive, unfiltered).stop_blockers() == ('drive_mismatch',)
    for current in (base, replace(drive, post_filter_sha256='3' * 64),
                    replace(drive, body_profile_sha256='4' * 64)):
        assert observed().with_stop_evidence(current, filtered).stop_blockers() == ('drive_mismatch',)


def test_demo_waiver_only_waives_absent_records(caplog, monkeypatch, reviewed):
    import logging
    from io import StringIO
    from . import stop_policy

    logger = logging.getLogger(stop_policy.__name__)
    output = StringIO()
    monkeypatch.setattr(logger, 'handlers', [logging.StreamHandler(output)])
    monkeypatch.setattr(logger, 'propagate', False)
    monkeypatch.setattr(logger, 'disabled', False)
    caplog.set_level(logging.WARNING, logger=logger.name)
    stop_blockers = stop_policy.stop_blockers
    drive, evidence = reviewed
    args = (None, None, drive, None)
    expected = ('brake_unverified', 'comm_loss_unverified')
    monkeypatch.delenv('demo_waiver', raising=False)
    assert stop_blockers(*args) == expected
    for value in ('OFF', '0', 'true', 'no'):
        monkeypatch.setenv('demo_waiver', value)
        assert stop_blockers(*args) == expected
    stop_policy._log_demo_waiver.cache_clear()
    for value in ('ON', '1'):
        monkeypatch.setenv('demo_waiver', value)
        assert not stop_blockers(*args)
    for name in ('brake_report', 'command_loss_report', 'board_loss_report', 'reconnect_report'):
        assert not stop_blockers(None, None, drive, replace(evidence, **{name: None}))
        assert stop_blockers(None, None, drive, replace(evidence, **{name: 'invalid'}))
    assert stop_blockers(False, None, drive, None)
    assert stop_blockers(None, False, drive, None)
    assert stop_blockers(None, None, drive, replace(evidence, environment='SIM')) == ('non_real_stop_evidence',)
    assert output.getvalue().splitlines() == ['미확인 출발 승인 상태']
    stop_policy._log_demo_waiver.cache_clear()
