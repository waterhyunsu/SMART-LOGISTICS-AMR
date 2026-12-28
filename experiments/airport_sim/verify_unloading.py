"""Public airport SIM only: restart A during movement and handoff and verify a single HOME."""
from collections import deque
from contextlib import closing, contextmanager
from http.client import HTTPConnection
import json
import math
from pathlib import Path
import signal
import socket
import sqlite3
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import monotonic
from uuid import uuid4

from action_msgs.msg import GoalStatus, GoalStatusArray
from mission_manager.slot_topic import make_publisher
from rclpy.qos import qos_profile_action_status_default
from nav_msgs.msg import Odometry
import rclpy

from report_runs import dispatch_events, require
from sim_environment import require_airport_sim
from verify_airport import wait


@contextmanager
def gateway(snapshot, database, mission, *, crash=False):
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    cmd = [sys.executable, '-m', 'mission_manager.web_gateway', '--cost-snapshot',
           str(snapshot), '--port', str(port), '--ros-args', '-p', 'use_sim_time:=true',
           '-p', 'monitor_bag_slots:=true', '-p', 'max_payload_bags:=2',
           '-p', 'bag_slot_topic:=bag_slots', '-p', f'database_path:={database}',
           '-p', f'mission_id:={mission}']
    with subprocess.Popen(cmd) as child:
        def request(action='state', *, expected=200, **params):
            require(child.poll() is None, 'A exited unexpectedly')
            conn = HTTPConnection('127.0.0.1', port, timeout=3)
            try:
                if action == 'state':
                    conn.request('GET', '/v1/state')
                else:
                    conn.request('POST', '/v1/' + action, json.dumps(dict(params, mission_id=mission)),
                                 {'Content-Type': 'application/json'})
                response = conn.getresponse()
                data = json.loads(response.read())
                require(response.status == expected, f'{action} {response.status}: {data}')
                if action == 'state':
                    require(data['mission_id'] == mission and data['source'] == 'SIM', 'Foreign A')
                elif expected == 200:
                    require(data['outcome'] == 'accepted', f'{action} rejected: {data}')
                return data
            finally:
                conn.close()

        try:
            yield request
        finally:
            if crash:
                # Only the gateway spawned in this context owns the temporary DB.
                require(child.poll() is None, 'A exited before fault injection')
                child.kill()
                require(child.wait(timeout=8) == -signal.SIGKILL, 'Crash injection failed')
            elif child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    child.kill()
                    raise
            if not crash:
                require(child.returncode == 0, f'A stopped with {child.returncode}')


def trial(node, snapshot, output, database, *, crash=False):
    mission = 'unload-' + uuid4().hex
    points = json.loads(snapshot.read_text())['metadata']['waypoints']
    beams = [False, False]
    publish = make_publisher(node)
    node.create_timer(.05, lambda: publish(beams))
    poses = deque(maxlen=1)

    def track(message):
        p = message.pose.pose.position
        poses.append((monotonic(), p.x, p.y))

    node.create_subscription(Odometry, '/airport/world_odom', track, 10)
    errors = {}
    statuses = {}

    def status(message):
        statuses.clear()
        for entry in message.status_list:
            statuses[bytes(entry.goal_info.goal_id.uuid).hex()] = entry.status

    node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                             status, qos_profile_action_status_default)

    def record(name):
        wait(node, lambda: poses and monotonic() - poses[-1][0] < .25, 5, 'No Gazebo pose')
        point = points[name]
        distance = math.dist(poses[-1][1:], (point['x'], point['y']))
        require(distance <= .4, f'{name} position mismatch: {distance}')
        errors[name] = distance
        print(name, distance)

    def observe(predicate, description, timeout=30, startup=False):
        latest = None
        next_check = 0

        def poll():
            nonlocal latest, next_check
            if monotonic() < next_check:
                return False
            next_check = monotonic() + .2
            try:
                latest = request()
            except ConnectionRefusedError:
                if startup and latest is None:
                    return False
                raise
            return predicate(latest)

        wait(node, poll, timeout, description)
        return latest

    with gateway(snapshot, database, mission, crash=crash) as request:
        observe(lambda s: s['ready'] and s['bag_slots']['dispatch_ready'], 'Readiness', startup=True)
        request('jobs', job_id='bag', pickup='S4', dropoff='G8')
        observe(lambda s: s['plan_status'] == 'applied', 'No initial plan')
        request('run')
        arrived = observe(lambda s: s['waiting_confirmation'], 'No pickup', 200)
        require(arrived['bag_slots']['target_slot'] == 1, 'Unexpected pickup slot')
        record('S4')
        beams[0] = True
        observe(lambda s: s['bag_slots']['handoff_ready'], 'Loaded bag missing')
        origin = poses[-1][1:]
        request('handoffs', step_id='bag-PICKUP', event_id='load')

        def moving(s):
            return (s['current_goal'] and s['current_goal']['step_id'] == 'bag-DROPOFF'
                    and not s['waiting_confirmation'] and math.dist(origin, poses[-1][1:]) > .5
                    and GoalStatus.STATUS_EXECUTING in statuses.values())

        goal = observe(moving, 'G8 movement not observed')['current_goal']
        active_id, = [gid for gid, code in statuses.items() if code == GoalStatus.STATUS_EXECUTING]
        displacement = math.dist(origin, poses[-1][1:])
        print('Restarting A during G8 execution', displacement)

    # D retains ownership of its active goal. Restarting A does not stop Nav2.
    with gateway(snapshot, database, mission, crash=crash) as request:
        held = observe(lambda s: s['recovery_required'] and s['ready'],
                       'No lock during active goal', startup=True)
        require(held['current_goal'] == goal and not held['run_authorized']
                and not held['waiting_confirmation']
                and statuses.get(active_id) == GoalStatus.STATUS_EXECUTING, 'G8 not active')
        require(request('run', expected=409)['error'] == 'recovery_pending', 'Early run accepted')

        def confirmed(s):
            require(s['current_goal'] == goal and not s['run_authorized'], 'Early advance')
            return s['waiting_confirmation']

        arrived = observe(confirmed, 'Missing G8 reconciliation', 200)
        require(arrived['handoff_requires_run'] and not arrived['recovery_required'],
                'Arrival restored execution approval')
        wait(node, lambda: statuses.get(active_id) == GoalStatus.STATUS_SUCCEEDED,
             5, 'Original G8 goal did not succeed')
        record('G8')
        request('run')
        ids = {}
        observed = {}
        start = monotonic()

        def delayed(s):
            require(s['current_goal'] == goal and s['waiting_confirmation']
                    and not s['bag_slots']['handoff_ready'], 'Advanced with bag still aboard')
            alert = s.get('unloading_alert')
            if not alert:
                return False
            level = alert['level']
            require(alert['mission_id'] == mission and alert['attempt_id'] == goal['attempt_id']
                    and alert['step_id'] == goal['step_id'] and alert['target_slot'] == 1
                    and alert['waypoint_id'] == 'G8', 'Wrong reminder')
            require(alert['elapsed_sec'] >= {'staff': 30, 'control': 60}[level], 'Early reminder')
            if level not in ids:
                observed[level] = round(monotonic() - start, 3)
                print('Reminder', level, alert['elapsed_sec'], observed[level])
            require(ids.setdefault(level, alert['alert_id']) == alert['alert_id'], 'Duplicate alert')
            return level == 'control'

        observe(delayed, 'No escalation', 90)
        require(list(ids) == ['staff', 'control'] and len(set(ids.values())) == 2, 'Reminder order')

    with gateway(snapshot, database, mission) as request:
        restored = observe(lambda s: s['ready'] and s['waiting_confirmation'],
                           'D could not confirm prior arrival', startup=True)
        require(restored['current_goal'] == goal and not restored['run_authorized']
                and restored['handoff_requires_run'] and not restored.get('unloading_alert'),
                'Wrong recovery boundary')
        handoff = dict(step_id=goal['step_id'], event_id='unload')
        blocked = request('handoffs', expected=409, **handoff)
        require(blocked['error'] == 'recovery_pending', 'Unapproved handoff')
        request('run')
        # The restored attempt starts a new observation interval. The event ID
        # at 30 seconds must still refer to the original durable notification.
        again = observe(lambda s: s.get('unloading_alert'), 'No restored staff alert', 50)
        require(again['unloading_alert']['level'] == 'staff'
                and again['unloading_alert']['alert_id'] == ids['staff']
                and again['current_goal'] == goal, 'Duplicate reminder after restart')
        beams[0] = False
        emptied = observe(lambda s: s['bag_slots']['handoff_ready'], 'No empty-slot confirmation')
        require(not emptied.get('unloading_alert'), 'Stale reminder')
        request('handoffs', **handoff)
        request('handoffs', **handoff)  # replay the same ID after a lost ACK
        done = observe(lambda s: s['mission_status'] == 'completed', 'HOME timeout', 240)
        require(len(done['steps']) == 2 and all(t['status'] == 'completed' for t in done['steps'])
                and not any(done['bag_slots']['jobs']), 'Incomplete handoff')
        record('HOME')

    with closing(sqlite3.connect(database)) as db:
        alerts = db.execute('SELECT level, alert_id FROM unloading_alerts').fetchall()
        state = json.loads(db.execute('SELECT snapshot FROM mission').fetchone()[0])
        require(len(alerts) == 2 and dict(alerts) == ids, 'Unexpected persisted reminders')
        require(state['handoff_results'] == {
            'load': ['bag-PICKUP', 'accepted'], 'unload': ['bag-DROPOFF', 'accepted'],
        }, 'Incorrect handoff ledger')
    output.write_text(json.dumps(dict(world_errors_m=errors, observed_seconds=observed,
                                      restart_mode="crash" if crash else "clean",
                                      restored_id_match=True, preapproval_status=409,
                                      restart_displacement_m=displacement, delivery_uuid=active_id,
                                      handoffs=len(state['handoff_results'])), indent=2) + '\n')


def audit(output):
    events = dispatch_events(output.with_suffix('.d.log'))
    require(len(events) == 6 and len({e[1] for e in events}) == 3, 'Unexpected goal count')
    evidence = json.loads(output.read_text())
    if output.stem == 'unload-crash':
        require(evidence.get('restart_mode') == 'crash', 'Missing crash confirmation')
    require(events[2][1] == evidence['delivery_uuid'],
            'Executing UUID differs from D delivery')
    for i, waypoint in enumerate(('S4', 'G8', 'HOME')):
        sent, result = events[2 * i:2 * i + 2]
        require(sent == ('SEND', sent[1], 'waypoint ' + waypoint)
                and result == ('RESULT', sent[1], 'SUCCEEDED'), f'Bad dispatch at {waypoint}')
    print('PASS', output.read_text())


if __name__ == '__main__':
    require_airport_sim()
    rclpy.init(args=[])
    with TemporaryDirectory() as temp:
        node = rclpy.create_node('airport_unloading_test')
        try:
            trial(node, Path(sys.argv[1]), Path(sys.argv[2]), Path(temp) / 'a.sqlite',
                  crash=sys.argv[3:] == ['unload-crash'])
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
