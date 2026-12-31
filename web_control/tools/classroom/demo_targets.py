"""강의실 지점과 A의 목표를 연결하는 오프라인 미리보기. 발송 기능은 없다."""
from experiments.classroom_prep.map.draft_points import IDS
from experiments.classroom_prep.real_field.destinations import FieldFiles
from mission_manager.navigation_boundary import DispatchTicket
from mission_manager.node import NavigationGoal

from app.main import waypoint_config


def classroom_layout(files: FieldFiles, revision: str):
    """E의 주문 선택지와 D의 지점이 같은 실측 자료인지 확인한다."""
    points = files.load(revision)
    if set(points) != set(IDS):
        raise ValueError('물류 시연에는 HOME, S1, S2, G1, G2 실측 지점이 필요합니다.')
    config = waypoint_config(files.waypoints)
    shown = {w['id']: (w['x'], w['y'], w['yaw']) for w in config['waypoints']}
    if shown != points:
        raise ValueError('관제 화면의 지점이 실측 자료와 다릅니다.')
    return config


def preview_target(files: FieldFiles, revision: str, ticket: DispatchTicket):
    """A가 이미 준비한 목표의 식별자를 유지하고 실측 지점만 해석한다."""
    if not isinstance(ticket, DispatchTicket) or not isinstance(ticket.goal, NavigationGoal):
        raise ValueError('A의 목표 정보가 필요합니다.')
    goal = ticket.goal
    if (goal.waypoint_id not in IDS or (goal.step_id is None) != (goal.waypoint_id == 'HOME')
            or not goal.attempt_id or not ticket.nav_goal_id):
        raise ValueError('시연 구간의 목표와 시도 번호를 확인하세요.')
    config = classroom_layout(files, revision)
    point = next(p for p in config['waypoints'] if p['id'] == goal.waypoint_id)
    return {'ticket': ticket, 'map_revision': revision, 'frame_id': 'map',
            'pose': (point['x'], point['y'], point['yaw'])}
