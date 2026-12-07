"""Optional Playwright smoke test against a fresh local virtual slot lab."""
from playwright.sync_api import expect, sync_playwright


def verify(page):
    page.goto('http://127.0.0.1:8012/lab/')
    page.set_default_timeout(10000)

    def check(condition):
        page.wait_for_function('snap?.a_connected && (' + condition + ')')

    check("snap.a_state.source==='MOCK' && snap.a_state.bag_slots.dispatch_ready")
    assert page.evaluate('virtual') == [False, False], 'use the virtual lab only'
    assert not page.evaluate('snap.a_state.jobs.length'), 'restart the lab first'
    page.click('#pair')
    check('snap.a_state.jobs.length===2 && snap.a_state.order.length===4')
    page.click('#run')
    for index, target in enumerate([1, 2, 2, 1]):
        check("snap.a_state.waiting_confirmation && "
              f"snap.a_state.steps.filter(s=>s.status==='completed').length==={index}")
        assert page.evaluate('snap.a_state.bag_slots.target_slot') == target
        expect(page.locator('#confirm')).to_be_disabled()
        if index == 0:
            page.click('#s2-1')
            check('snap.a_state.bag_slots.alarm')
            expect(page.locator('#confirm')).to_be_disabled()
            page.click('#s2-x')
            check('snap.a_state.bag_slots.occupied[1]===null')
            expect(page.locator('#confirm')).to_be_disabled()
            page.click('#s2-0')
            check('snap.a_state.bag_slots.occupied[1]===false')
        page.click(f'#s{target}-{int(index < 2)}')
        check('snap.a_state.bag_slots.handoff_ready')
        page.click('#confirm')
    check("snap.a_state.mission_status==='completed'")
    assert page.evaluate("snap.handoffs.filter(h=>h.status==='ACCEPTED').length") == 4
    assert page.evaluate('snap.a_state.bag_slots.jobs') == [None, None]
    page.goto('http://127.0.0.1:8012/')
    expect(page.locator('#mission-status')).to_contain_text('완료')


if __name__ == '__main__':
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch()
        try:
            verify(browser.new_page())
            print('PASS: wrong slot, unknown, four handoffs, HOME, E dashboard')
        finally:
            browser.close()
