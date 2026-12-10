"""Ordering of A snapshots on a newly connected dashboard."""
import asyncio
import json

from fastapi import WebSocketDisconnect

from app.main import create_app


def test_slow_initial_snapshot_cannot_replace_completed_home(db_path):
    async def run():
        entered = asyncio.Event()
        release = asyncio.Event()
        close = asyncio.Event()
        frames = []

        class Mission:
            status = 'returning_home'

            async def snapshot(self):
                captured = self.status
                if not entered.is_set():
                    entered.set()
                    await release.wait()
                return {'mission_id': 'm', 'mission_status': captured}

        class Socket:
            async def accept(self):
                pass

            async def send_text(self, text):
                frames.append(json.loads(text)['a_state']['mission_status'])

            async def receive_text(self):
                await close.wait()
                raise WebSocketDisconnect()

        mission = Mission()
        app = create_app(db_path, mission, run_mode='SIM', auto_sync=False)
        endpoint = next(route.endpoint for route in app.routes if route.path == '/ws')
        joining = asyncio.create_task(endpoint(Socket()))
        try:
            await asyncio.wait_for(entered.wait(), 1)
            mission.status = 'completed'
            change = asyncio.create_task(app.state.svc.on_change())
            await asyncio.sleep(0)  # Allow the concurrent notification to start.
            release.set()
            await asyncio.wait_for(change, 1)
        finally:
            release.set()
            close.set()
            await asyncio.wait_for(joining, 1)
            app.state.db.close()
        assert frames[-1] == 'completed'
        assert 'returning_home' not in frames[frames.index('completed') + 1:]

    asyncio.run(run())
