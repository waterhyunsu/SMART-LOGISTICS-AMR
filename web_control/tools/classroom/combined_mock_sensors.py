"""A 결합 MOCK(combined_mock.py)을 그대로 띄우되, 적재함 센서를 손으로 조작할 수 있게 감싼 시험 도구 (저장소 밖, A 파일 수정 없음).

- 기본: 센서 자동 변경 끔 → 도착해도 칸 값이 저절로 바뀌지 않는다. 직원이 가방을 넣고/꺼낸 것을
  POST /v1/mock/sensors {"slot":1,"value":true|false|null} 로 흉내 낸다 (실제 적외선 센서 대신).
- --auto 를 주면 A 기본과 같이 도착 1.5초 뒤 자동으로 바뀐다.

실행: PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tools/classroom/combined_mock_sensors.py --database /tmp/x/a.sqlite
"""
import argparse
import json
import sys
from pathlib import Path

from aiohttp import web

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "experiments/classroom_prep/operator"))

import app.mock_mission as mm  # noqa: E402

INSTANCES = []
_orig_init = mm.MockMissionManager.__init__


def _init(self, *a, **k):
    _orig_init(self, *a, **k)
    INSTANCES.append(self)


mm.MockMissionManager.__init__ = _init

import combined_mock  # noqa: E402  (MockMissionManager 를 이름으로 가져가므로 패치 뒤에 import)
import functools  # noqa: E402
from mission_manager import navigation_mock as nm  # noqa: E402
from mission_manager.navigation_commands import Conditions  # noqa: E402

# 무적재 이동 MOCK 을 받은 강의실 지도에 맞춘다 (시험용, A 파일은 그대로):
# 지도 버전 = classroom_20261218_r01, HOME = 지도 원점(0,0), 목적지 = E stops.json 과 같은 임시 좌표
STOPS_FILE = Path.home() / "maps/classroom_20261218_r01/stops.json"   # 저장소 밖 (비공개 지도)
MAP_REVISION = "classroom_20261218_r01"


def classroom_stops():
    stops = json.loads(STOPS_FILE.read_text(encoding="utf-8"))["stops"]
    nm._POSES.clear()
    nm._POSES.update({k: (float(v["x"]), float(v["y"]), 0.0) for k, v in stops.items()})
    order = [k for k in stops if k != "HOME"] + ["HOME"]
    combined_mock.WAYPOINTS = STOPS_FILE.with_name("waypoints.json")   # 물류도 같은 강의실 지점 이름·좌표
    nm.Conditions = functools.partial(Conditions, map_revision=MAP_REVISION, waypoints=tuple(order))
    return order

combined_mock.MockMissionManager = mm.MockMissionManager

# 무적재 MOCK 인스턴스도 잡아 둔다 (위치를 물류 쪽과 하나로 맞추기 위해)
NAV_INSTANCES = []
_nav_init = nm._Classroom.__init__


def _nav_init_hook(self, *a, **k):
    _nav_init(self, *a, **k)
    NAV_INSTANCES.append(self)


nm._Classroom.__init__ = _nav_init_hook


def one_pose(mock, nav):
    """로봇은 한 대: 마지막으로 움직인 쪽 위치를 다른 쪽에 복사 (0.2초마다)."""
    import asyncio
    last = {"nav": None, "log": None}

    def near_wp(x, y):
        for k, w in mock.wps.items():
            if abs(w["x"] - x) < 1e-6 and abs(w["y"] - y) < 1e-6:
                return k
        return None

    async def loop(app):
        async def run():
            while True:
                nv = (round(nav.pose[0], 4), round(nav.pose[1], 4))
                lg = (round(mock.robot["x"], 4), round(mock.robot["y"], 4))
                if last["nav"] is not None and nv != last["nav"] and not mock.move:
                    mock.robot = {"x": nv[0], "y": nv[1]}          # 무적재로 움직임 → 물류 위치도
                    mock.at_wp = near_wp(*nv)
                    lg = nv
                elif last["log"] is not None and lg != last["log"]:
                    nav.pose = (lg[0], lg[1], 0.0)                   # 물류로 움직임 → 무적재 위치도
                    nv = lg
                last["nav"], last["log"] = nv, lg
                await asyncio.sleep(0.2)
        task = asyncio.create_task(run())
        yield
        task.cancel()
    return loop


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--database", required=True)
    ap.add_argument("--scenario", default="arrive", choices=["arrive", "hold", "obstacle", "not-ready", "busy"])
    ap.add_argument("--port", type=int, default=18766)
    ap.add_argument("--auto", action="store_true", help="도착 1.5초 뒤 센서 자동 변경 (A 기본)")
    ap.add_argument("--one-mission", action="store_true", help="완료 뒤 새 운행을 열지 않음 (A 기본: 노드 하나에 미션 하나)")
    ap.add_argument("--a-stops", action="store_true", help="A MOCK 원래 지점(S1·HOME, classroom-example-01) 그대로")
    args = ap.parse_args()
    stops = None if args.a_stops else classroom_stops()
    app = combined_mock.create_app(args.database, args.scenario)
    mock = INSTANCES[-1]
    if NAV_INSTANCES and not args.a_stops:
        nav = NAV_INSTANCES[-1]
        nav.pose = (mock.robot["x"], mock.robot["y"], 0.0)   # 시작 위치도 같게 (HOME)
        app.cleanup_ctx.append(one_pose(mock, nav))
    mock.sensor_auto = args.auto
    mock.next_mission_after = None if args.one_mission else 3.0   # 운행 종료 3초 보인 뒤 새 미션 (E MOCK 선택 기능)

    async def sensors(request):
        body = json.loads(await request.read() or b"{}")
        if "auto" in body and body["auto"] is not None:
            mock.sensor_auto = bool(body["auto"])
        if body.get("slot") in (1, 2):
            mock.set_sensor(body["slot"], body.get("value"))
        return web.json_response({"auto": mock.sensor_auto, "occupied": mock.occupied})

    app.router.add_post("/v1/mock/sensors", sensors)
    print(f"A MOCK + 수동 센서 (auto={mock.sensor_auto}, 다음 운행={mock.next_mission_after}, 무적재 지점={stops or 'A 원래'}) :{args.port}", flush=True)
    web.run_app(app, host="127.0.0.1", port=args.port)


if __name__ == "__main__":
    main()
