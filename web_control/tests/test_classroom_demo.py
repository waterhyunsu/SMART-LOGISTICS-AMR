"""실측 파일 대신 합성 지도, 발송 대신 A의 목표 미리보기를 사용한다."""
from dataclasses import replace

import pytest


def test_measured_classroom_layout_and_target_preview(tmp_path):
    pytest.importorskip('rclpy')
    pytest.importorskip('logistics_msgs.msg')
    from experiments.classroom_prep.real_field.test_destinations import EXTRA, packet
    from mission_manager.navigation_boundary import DispatchTicket
    from mission_manager.node import NavigationGoal
    from tools.classroom.demo_targets import classroom_layout, preview_target

    files, revision = packet(tmp_path / 'five', extra=EXTRA)
    layout = classroom_layout(files, revision)
    assert set(layout['pickups']) == {'S1', 'S2'}
    assert set(layout['dropoffs']) == {'G1', 'G2'}
    for name in ('S1', 'S2', 'G1', 'G2', 'HOME'):
        goal = NavigationGoal('mission', None if name == 'HOME' else 'step', 1, name, 'attempt')
        ticket = DispatchTicket(goal, 'a' * 32)
        preview = preview_target(files, revision, ticket)
        assert preview['ticket'] is ticket
        assert preview['map_revision'] == revision
        assert preview['pose'] == files.load(revision)[name]
    with pytest.raises(ValueError):
        preview_target(files, revision, replace(ticket, goal=replace(goal, waypoint_id='F75')))
    with pytest.raises(ValueError):
        preview_target(files, 'wrong-revision', ticket)
    partial, partial_revision = packet(tmp_path / 'partial')
    with pytest.raises(ValueError):
        classroom_layout(partial, partial_revision)
