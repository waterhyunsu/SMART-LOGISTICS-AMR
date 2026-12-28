"""Loopback demo for the A/E contract. Only synthetic inputs and in-process D events."""
import argparse
import asyncio
from contextlib import closing, suppress
import logging
import sqlite3
from time import monotonic

from aiohttp import web

from mission_manager.navigation_commands import (
    Conditions, NavigationCommands, NavigationError, validate_command_id,
)
from mission_manager.navigation_http import make_app


# Synthetic coordinates only. There is no ROS client, map loader or REAL mode.
_POSES = {'S1': (3.5, 1.0, 0.0), 'HOME': (2.2, 2.35, 0.0)}


class _Classroom:
    def __init__(self, path, scenario, interval, *, existing_only=False):
        self.closing = False
        self.failed = False
        self.scenario = scenario
        self.interval = interval
        self.poses = dict(_POSES)
        self.pose = self.poses['HOME']
        self.stopped = True
        self.task = None
        self.cancel = None
        self.commands = NavigationCommands(
            path, sample=self.sample, dispatch=self.start, request_cancel=self.request_cancel,
            existing_only=existing_only)

    def sample(self):
        if self.closing or self.failed or self.scenario == 'not-ready':
            return Conditions()
        return Conditions(pose=self.pose, stamp=monotonic(), hardware=True, navigation=True,
                          approved=True, stopped=self.stopped,
                          logistics_busy=self.scenario == 'busy')

    def start(self, ticket):
        self.stopped = False
        self.cancel = asyncio.Event()
        self.task = asyncio.create_task(self.run(ticket, self.cancel))

    def request_cancel(self, ticket):
        self.cancel.set()

    async def run(self, ticket, cancel):
        try:
            await self._simulate(ticket, cancel)
        except Exception:
            # A completed task no longer proves idle. The next observation
            # latches REVIEW once SQLite permits writes, without resending.
            self.failed = True
            logging.getLogger(__name__).exception("MOCK event failed for %s", ticket.command_id)

    async def _simulate(self, ticket, cancel):
        await asyncio.sleep(self.interval)
        if not self.commands.report(ticket, 1, 'ACCEPTED'):
            return
        steps = ['SUCCEEDED']
        if self.scenario == 'obstacle':
            steps = ['WAITING_OBSTACLE', 'NAVIGATING', 'SUCCEEDED']
        if self.scenario == 'hold':
            await cancel.wait()
        for seq, event in enumerate(steps, start=2):
            with suppress(TimeoutError):
                await asyncio.wait_for(cancel.wait(), self.interval)
            if cancel.is_set():
                await asyncio.sleep(self.interval)
                # The simulated stop precedes its report, while the task is still running.
                self.stopped = True
                self.commands.report(ticket, seq, 'CANCELED', stopped=True,
                                     no_active_goal=True, no_pending_dispatch=True)
                return
            if not self.commands.report(ticket, seq, event, nav2_error_code=0):
                return
            if event == 'SUCCEEDED':
                self.pose = self.poses[ticket.waypoint_id]
                self.stopped = True

    async def shutdown(self, app):
        # run_app drains request-created tasks before on_cleanup. Interrupt now
        # so hold cannot hang shutdown and a pending success cannot be recorded.
        self.closing = True
        if self.task is not None:
            self.task.cancel()
            with suppress(asyncio.CancelledError):
                await self.task

    async def cleanup(self, app):
        self.commands.close()


def create_app(database, scenario='arrive', *, interval=1.0, configure=None):
    classroom = _Classroom(database, scenario, interval)
    try:
        app = make_app(classroom.commands)
        if configure is not None:
            configure(app, classroom.commands, classroom, classroom.poses)
    except Exception:
        classroom.commands.close()
        raise
    app.on_shutdown.append(classroom.shutdown)
    app.on_cleanup.append(classroom.cleanup)
    return app


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument('--database', required=True, help='dedicated MOCK SQLite file')
    parser.add_argument('--port', type=int, default=18766)
    options = parser.add_mutually_exclusive_group()
    options.add_argument('--scenario', choices=['arrive', 'hold', 'obstacle', 'not-ready', 'busy'],
                         default='arrive')
    options.add_argument('--confirm-idle', metavar='COMMAND_ID',
                         help='offline MOCK only: confirm this stopped run and exit')
    options.add_argument('--logistics-status', action='store_true',
                         help='offline MOCK only: show a held logistics claim')
    options.add_argument('--confirm-logistics-idle', metavar='TOKEN',
                         help='offline MOCK only: retire an interrupted logistics reservation')
    options.add_argument('--retire-missing', metavar='COMMAND_ID',
                         help='offline MOCK only: block a reconciled, never received ID')
    parser.add_argument('--reconciled', action='store_true',
                        help='confirm E has no unsent request and the original MOCK is stopped')
    settings = parser.parse_args(args)
    if settings.reconciled != (settings.retire_missing is not None):
        parser.error('--retire-missing and --reconciled must be used together')
    if (settings.retire_missing is not None or settings.logistics_status
            or settings.confirm_logistics_idle is not None or settings.confirm_idle is not None):
        # Never initialize a missing ledger, run startup recovery on a status
        # query, or close a different owner as a side effect of a failed check.
        try:
            with closing(_Classroom(settings.database, 'hold', 1.0, existing_only=True).commands) as a:
                if settings.logistics_status:
                    print(a.logistics_claim())
                elif settings.confirm_logistics_idle is not None:
                    if not a.confirm_logistics_idle(settings.confirm_logistics_idle):
                        parser.error('no matching interrupted MOCK logistics reservation')
                    print('Interrupted MOCK logistics reservation closed without confirming arrival')
                elif settings.confirm_idle is not None:
                    key = validate_command_id(settings.confirm_idle)
                    if not a.confirm_idle(key, approved=True, no_active_goal=True,
                                          no_pending_dispatch=True):
                        parser.error('no matching held MOCK command')
                    print(a.get(key))
                else:
                    key = validate_command_id(settings.retire_missing)
                    if not a.retire(key, reconciled=True, approved=True,
                                    no_active_goal=True, no_pending_dispatch=True):
                        parser.error('command already recorded or MOCK robot reserved')
                    print(f'{key}: retired_command')
        except NavigationError as exc:
            parser.error(exc.reason)
        except BlockingIOError:
            parser.error('the MOCK ledger is locked, stop its server first')
        except (OSError, sqlite3.Error, ValueError):
            parser.error('stop the MOCK server and specify its existing navigation database')
        return
    web.run_app(create_app(settings.database, settings.scenario),
                host='127.0.0.1', port=settings.port)


if __name__ == '__main__':
    main()
