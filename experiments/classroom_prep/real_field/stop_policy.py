"""Reuse reviewed field records without changing live observations or grants.

Only the trusted local owner supplies references to A/C-accepted physical
records. A digest identifies the reviewed bytes, it does not certify a test.
Never populate these fields from a CLI, an HTTP request or a lock indication.
"""
from collections.abc import Mapping
from dataclasses import dataclass
from functools import cache
from hashlib import file_digest
from pathlib import Path
import logging
import os
import re


def _digest(value):
    return type(value) is str and re.fullmatch('[0-9a-f]{64}', value) is not None


@dataclass(frozen=True)
class DriveConfig:
    """Identity of the robot and deployed drive chain, including watchdog settings."""
    robot_id: str
    host_sha256: str
    opencr_sha256: str
    motor_config_sha256: str
    post_filter_sha256: str | None = None
    body_profile_sha256: str | None = None

    def complete(self):
        binary, profile = self.post_filter_sha256, self.body_profile_sha256
        if binary is not None or profile is not None:
            if not (_digest(binary) and _digest(profile) and binary != profile):
                return False
        return (type(self.robot_id) is str and bool(self.robot_id.strip())
                and all(_digest(v) for v in (
                    self.host_sha256, self.opencr_sha256, self.motor_config_sha256)))


@dataclass(frozen=True)
class StopEvidence:
    """References to accepted physical stops and no restart without a new grant.

    The same report may cover multiple cases. Missing or withdrawn findings
    stay None. Neither stationary diagnostics nor mock traces qualify.
    """
    drive: DriveConfig
    environment: str
    brake_report: str | None = None
    command_loss_report: str | None = None
    board_loss_report: str | None = None
    reconnect_report: str | None = None


_REPORTS = ('brake_report', 'command_loss_report', 'board_loss_report', 'reconnect_report')


def _report_digest(path, case):
    try:
        if not path.is_file() or not path.stat().st_size:
            raise ValueError(f'missing or empty {case}')
        with path.open('rb') as report:
            return file_digest(report, 'sha256').hexdigest()
    except OSError as exc:
        raise ValueError(f'unreadable {case}') from exc


def reviewed_stop_evidence(reviewed_drive: DriveConfig, *,
                           approved_sha256: Mapping[str, str],
                           report_paths: Mapping[str, str | Path] | str | Path) -> StopEvidence:
    """Check local files against A/C's prior REAL review for this configuration.

    A shared file needs one path. Every case still needs its own review entry.
    The owner still checks the current drive, live observations and each grant.
    """
    if type(reviewed_drive) is not DriveConfig or not reviewed_drive.complete():
        raise ValueError('incomplete reviewed drive')
    if isinstance(report_paths, (str, Path)):
        report_paths = dict.fromkeys(_REPORTS, report_paths)
    for name, entries in (('approved_sha256', approved_sha256), ('report_paths', report_paths)):
        if not isinstance(entries, Mapping):
            raise ValueError(f'expected {name} by case')
        missing = [case for case in _REPORTS if case not in entries]
        if missing:
            raise ValueError(f'missing {name} for {", ".join(missing)}')
        if entries.keys() != set(_REPORTS):
            raise ValueError(f'unknown case in {name}')
    digests = {}
    verified = {}
    for case in _REPORTS:
        expected, source = approved_sha256[case], report_paths[case]
        if not _digest(expected) or not isinstance(source, (str, Path)):
            raise ValueError(f'invalid review for {case}')
        path = Path(source)
        if path not in digests:
            digests[path] = _report_digest(path, case)
        if digests[path] != expected:
            raise ValueError(f'changed {case}')
        verified[case] = digests[path]
    return StopEvidence(reviewed_drive, 'REAL', **verified)


@cache
def _log_demo_waiver():
    logging.getLogger(__name__).warning("미확인 출발 승인 상태")


def stop_blockers(brake, comm_loss, drive, evidence):
    """Only an explicit demo waiver can defer all four absent reports.

    Preserve live vetoes and reject inconsistent or incomplete supplied records.
    """
    waiver = os.getenv('demo_waiver', '').upper() in ('1', 'ON')
    if waiver:
        _log_demo_waiver()
    if evidence is not None:
        if type(evidence) is not StopEvidence or evidence.environment != 'REAL':
            return ('non_real_stop_evidence',)
        if (type(drive) is not DriveConfig or not drive.complete()
                or type(evidence.drive) is not DriveConfig or not evidence.drive.complete()):
            return ('drive_unverified',)
        if evidence.drive != drive:
            return ('drive_mismatch',)

    def has_report(name):
        value = getattr(evidence, name, None)
        return _digest(value) or (waiver and value is None)

    reasons = []
    if brake is not True and not (brake is None and has_report('brake_report')):
        reasons.append('brake_unverified')
    if comm_loss is not True and not (
            comm_loss is None and all(has_report(name) for name in _REPORTS[1:])):
        reasons.append('comm_loss_unverified')
    return tuple(reasons)
