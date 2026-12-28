import pytest

from stop_evidence import StopEvidence


def stationary(proof, pos=(0., 0., 0.)):
    for i in range(61):
        proof.position(1_000_000_000 + i * 36_000_000, pos, i * .036, 1_000_000_000 + i * 36_000_000)


def test_requires_every_owned_child_terminal_and_fresh_stillness():
    p = StopEvidence({'mine', 'replacement'})
    p.status({'mine': 6, 'replacement': 2})
    stationary(p)
    assert not p.confirmed(3_160_000_000, 2.16)
    p.status({'replacement': 5})
    assert not p.confirmed(3_160_000_000, 2.16)
    stationary(p)
    assert p.confirmed(3_160_000_000, 2.16)
    assert not p.confirmed(3_160_000_000, 3.)
    assert not p.confirmed(4_000_000_000, 2.16)
    assert not p.confirmed(2_000_000_000, 2.16)
    p.position(3_196_000_000, (0.1, 0., 0.), 2.196, 3_196_000_000)
    assert not p.confirmed(3_196_000_000, 2.196)


@pytest.mark.parametrize('state', [0, 1, 2, 3])
def test_foreign_goal_vetoes_release_without_becoming_a_cancel_target(state):
    p = StopEvidence({'owned'})
    p.status({'owned': 5})
    stationary(p)
    assert p.confirmed(3_160_000_000, 2.16)
    p.status({'foreign': state})
    assert not p.confirmed(3_160_000_000, 2.16)
    assert not p.cancel_targets()
    p.status({'foreign': 6})
    assert not p.confirmed(3_160_000_000, 2.16)


def test_no_children_or_unseen_child_keeps_hold():
    for children in (set(), {'unknown'}):
        p = StopEvidence(children)
        p.status({'foreign': 4})
        stationary(p)
        assert not p.confirmed(3_160_000_000, 2.16)


def test_reason_distinguishes_world_clock_from_host_delay():
    proof = StopEvidence({'mine'})
    assert proof.hold_reason(0, 0.) == 'motion_goal_unresolved'
    proof.status({'mine': 5})
    assert proof.hold_reason(0, 0.) == 'no_world_pose'
    stationary(proof)
    assert proof.hold_reason(3_159_999_999, 2.16) == 'pose_ahead_of_clock'
    assert proof.hold_reason(3_410_000_001, 2.16) == 'pose_stale'
    assert proof.hold_reason(3_160_000_000, 2.411) == 'receipt_clock_or_age'
    assert proof.confirmed(3_160_000_000, 2.16)


@pytest.mark.parametrize('received,pose', [
    (2.10, (0., 0., 0.)), (float('nan'), (0., 0., 0.)),
    (2.18, (0., 0., float('inf'))), (2.18, (0., 0.))])
def test_bad_observation_breaks_continuity(received, pose):
    proof = StopEvidence({'mine'})
    proof.status({'mine': 5})
    stationary(proof)
    proof.position(3_180_000_000, pose, received, 3_180_000_000)
    proof.position(3_200_000_000, (0., 0., 0.), 2.20, 3_200_000_000)
    assert not proof.confirmed(3_200_000_000, 2.20)
