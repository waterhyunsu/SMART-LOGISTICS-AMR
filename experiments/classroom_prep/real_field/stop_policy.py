"""Reuse reviewed field records without changing live observations or grants.

Only the trusted local owner supplies references to A/C-accepted physical
records. A digest identifies the reviewed bytes, it does not certify a test.
Never populate these fields from a CLI, an HTTP request or a lock indication.
"""
from dataclasses import dataclass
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

    def complete(self):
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


def stop_blockers(brake, comm_loss, drive, evidence):
    """Prior evidence may fill an unknown result, never override a live veto."""
    if evidence is not None:
        if type(evidence) is not StopEvidence or evidence.environment != 'REAL':
            return ('non_real_stop_evidence',)
        if (type(drive) is not DriveConfig or not drive.complete()
                or type(evidence.drive) is not DriveConfig or not evidence.drive.complete()):
            return ('drive_unverified',)
        if evidence.drive != drive:
            return ('drive_mismatch',)

    reasons = []
    if brake is not True and not (
            brake is None and evidence and _digest(evidence.brake_report)):
        reasons.append('brake_unverified')
    if comm_loss is not True and not (
            comm_loss is None and evidence and all(_digest(v) for v in (
                evidence.command_loss_report, evidence.board_loss_report,
                evidence.reconnect_report))):
        reasons.append('comm_loss_unverified')
    return tuple(reasons)
