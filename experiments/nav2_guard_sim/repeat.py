"""Alternate empty and box SIM trials via the same browser controls as an operator."""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

from .audit_circuit import audit, measure
from experiments.classroom_prep.real_field.budget_trace import compare


def contrast(empty, box):
    """Did the S2 to G1 trace actually divert around the test box?"""
    reference = empty['state']
    obstacle = box['state']['obstacle']
    if (not obstacle or reference['obstacle'] is not None or any(
            reference[k] != box['state'][k] for k in ('points', 'origin', 'resolution'))):
        raise ValueError('expected the same circuit with and without a box')

    def section(data):
        first = data['legs']['S2']['end_sample'] - 1
        end = data['legs']['G1']['end_sample']
        return measure(data['track'][first:end], obstacle)

    direct, detour = section(empty), section(box)
    if direct['center_to_box_m'] != 0 or detour['center_to_box_m'] <= 0:
        raise ValueError('missing baseline crossing or detour')
    return dict(baseline_m=direct['world_m'], detour_m=detour['world_m'],
                center_to_box_m=detour['center_to_box_m'])


def run(browser, source, draft, out, obstacle, recover):
    args = [sys.executable, '-m', 'experiments.nav2_guard_sim.trial',
            '--log', str(out/'stack.log'), '--circuit', str(source), str(draft), str(out)]
    if obstacle:
        args.extend(['--obstacle', *map(str, obstacle)])
    if out.exists():
        raise FileExistsError(out)
    env = dict(os.environ, ROS_LOG_DIR=str(out/'log'), ROS_HOME=str(out/'ros'))
    page = browser.new_page(viewport={'width': 1280, 'height': 780})
    try:
        with out.with_suffix('.log').open('x') as log:
            process = subprocess.Popen(args, stdout=log, stderr=log, env=env)
            try:
                until = time.monotonic() + 30
                while not (out/'url').is_file():
                    if process.poll() is not None or time.monotonic() > until:
                        raise RuntimeError('SIM dashboard unavailable')
                    time.sleep(.1)
                url = (out/'url').read_text()
                if not re.fullmatch(r'http://127\.0\.0\.1:[0-9]+', url):
                    raise ValueError('expected local SIM dashboard')
                page.goto(url)
                page.wait_for_selector('body[data-status="READY"]', timeout=80000)
                page.locator('#start').click()
                while True:
                    page.wait_for_selector('body:is([data-status="DONE"], [data-status="FAILED"], '
                                           '[data-status="STOPPED"])', timeout=500000)
                    if page.locator('body').get_attribute('data-status') != 'STOPPED':
                        break
                    if not recover:
                        page.locator('#stop').click()
                        process.wait(timeout=40)
                        raise RuntimeError('interrupted SIM trial')
                    print('SIM cancellation and standstill verified, requesting same stop', flush=True)
                    page.locator('#start').click()
                    page.wait_for_selector('body:not([data-status="STOPPED"])', timeout=5000)
                # Read before the HTTP service goes offline during teardown.
                done = (page.locator('body').get_attribute('data-status') == 'DONE'
                        and page.locator('#progress').inner_text() == '5 / 5')
                page.screenshot(path=str(out/'final.png'))
                if process.wait(timeout=55) or not done:
                    raise RuntimeError('SIM failed, inspect private trial log')
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    process.wait(timeout=40)
    finally:
        page.close()
    evidence = json.loads((out/'result.json').read_text())
    if evidence['state']['obstacle'] != (obstacle[:4] if obstacle else None):
        raise RuntimeError('unexpected obstacle')
    report = dict(sim=audit(evidence), projection=compare(evidence))
    (out/'audit.json').write_text(json.dumps(report, allow_nan=False, indent=2))
    if any(leg['first_stop'] is not None for leg in report['projection']['legs'].values()):
        raise RuntimeError('projected field limit reached')
    return round(evidence['state']['distance'], 3), len(evidence['state']['interruptions'])


def main():
    from playwright.sync_api import sync_playwright
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('draft', type=Path)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--obstacle', type=float, nargs=5, required=True)
    parser.add_argument('--recover', action='store_true',
                        help='exercise simulated operator reissue after verified cancellation')
    args = parser.parse_args()
    parent = args.folder.resolve()
    if any((p/'.git').exists() for p in parent.parents):
        parser.error('use private storage outside git')
    os.umask(0o077)
    parent.mkdir(mode=0o700)
    with sync_playwright() as pw:
        browser = pw.chromium.launch()
        try:
            for name in ('empty1', 'box1', 'empty2', 'box2'):
                print('Starting', name, flush=True)
                distance, stops = run(browser, args.source, args.draft, parent/name,
                                      args.obstacle if name.startswith('box') else None,
                                      args.recover)
                print('Finished', name, distance, 'm, interruptions:', stops, flush=True)
                if name.startswith('box'):
                    pair = [json.loads((parent/(prefix+name[-1])/'result.json').read_text())
                            for prefix in ('empty', 'box')]
                    print('S2 to G1', contrast(*pair), flush=True)
        finally:
            browser.close()


if __name__ == '__main__':
    main()
