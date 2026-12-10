"""Replay a lost order acknowledgment in a fresh local airport Gazebo mission."""
import argparse

from playwright.sync_api import expect, sync_playwright


def verify(page, port):
    url = f'http://127.0.0.1:{port}'
    # A fresh dashboard may load just as E restarts. It must recover without a reload.
    page.route('**/api/config', lambda route: route.fulfill(status=503), times=1)
    streams = []

    def forward_stream(socket):
        streams.append(socket)
        socket.connect_to_server()

    page.route_web_socket('**/ws', forward_stream)
    page.goto(url)
    page.wait_for_function(
        "S.snap?.run_mode === 'SIM' && S.snap.a_connected && "
        "S.snap.a_state.source === 'SIM' && S.snap.a_state.ready",
        timeout=60000,
    )
    initial = page.evaluate("S.snap")
    mission = initial['a_state']
    if (mission['steps'] or mission['current_goal'] or mission['recovery_required']
            or mission['run_authorized'] or initial['job_requests'] or initial['handoffs']
            or 'bag_slots' in mission):
        raise RuntimeError('Use fresh A and E databases and the airport SIM without slot sensors.')

    page.select_option('[name=pickup]', 'S4')
    page.select_option('[name=dropoff]', 'G8')
    submit = page.locator('#job-form [type=submit]')

    def drop_accepted_reply(route):
        response = route.fetch()
        assert response.status == 201 and response.json()['status'] == 'ACCEPTED'
        route.abort('failed')

    page.route('**/api/job-requests', drop_accepted_reply, times=1)
    submit.click()
    expect(submit).to_have_text('같은 요청 확인')
    page.reload()
    expect(submit).to_have_text('같은 요청 확인')
    submit.click()
    expect(page.locator('#new-job')).to_be_visible()
    snapshot = page.request.get(url + '/api/state').json()
    assert len(snapshot['job_requests']) == len(snapshot['a_state']['jobs']) == 1
    assert snapshot['job_requests'][0]['job_id'] == snapshot['a_state']['jobs'][0]['job_id']

    run = page.locator('#run-btn')
    expect(run).to_be_enabled()
    streams[-1].close()
    expect(run).to_be_disabled()
    expect(run).to_be_enabled(timeout=15000)
    run.click()
    for waypoint, kind, label in [('S4', 'PICKUP', '적재 확인'), ('G8', 'DROPOFF', '하역 확인')]:
        confirm = page.locator('[data-handoff]').filter(has_text=label)
        confirm.wait_for(timeout=240000)
        step_id = confirm.get_attribute('data-handoff')
        state = page.request.get(url + '/api/state').json()['a_state']
        step = next(s for s in state['steps'] if s['step_id'] == step_id)
        assert state['waiting_confirmation'] and (step['waypoint_id'], step['kind']) == (waypoint, kind)
        confirm.click()

    page.wait_for_function("S.snap?.a_state?.mission_status === 'completed'", timeout=240000)
    snapshot = page.request.get(url + '/api/state').json()
    steps = snapshot['a_state']['steps']
    receipts = snapshot['handoffs']
    assert snapshot['a_state']['mission_id'] == mission['mission_id']
    assert len(snapshot['job_requests']) == len(snapshot['a_state']['jobs']) == 1
    assert len(steps) == len(receipts) == len({r['event_id'] for r in receipts}) == 2
    assert {r['step_id'] for r in receipts} == {s['step_id'] for s in steps}
    assert all(r['status'] == 'ACCEPTED' for r in receipts)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8000, help='Local E SIM web port')
    args = parser.parse_args()
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch()
        try:
            verify(browser.new_page(), args.port)
            print('PASS: browser replay, one S4 → G8 order, two accepted handoffs, mission completed')
        finally:
            browser.close()
