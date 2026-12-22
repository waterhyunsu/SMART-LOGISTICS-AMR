"""E 결합 MOCK 웹 서버 (combined_web.py 와 같은 검사·연결), 단 PC 관제도 강의실 지도·지점을 쓴다. 시험 도구 — A 파일 수정 없음.

실행: PYTHONPATH=ros2_ws/src/mission_manager:web_control python3 web_control/tools/classroom/combined_web_classroom.py --database /tmp/x/e.sqlite
"""
import argparse
import os
from pathlib import Path

ROOM = Path.home() / "maps/classroom_20261218_r01"   # 저장소 밖 (비공개 지도)
os.environ.setdefault("NAV_MAP_FILE", str(ROOM / "map.yaml"))   # 휴대폰 무적재 지도도 같은 파일


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--database", type=Path, required=True)
    ap.add_argument("--a-port", type=int, default=18766)
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()
    os.environ["WEB_CONTROL_NO_APP"] = "1"
    import httpx
    import uvicorn
    from app.http_mission import HttpMissionClient
    from app.main import create_app

    url = f"http://127.0.0.1:{args.a_port}"
    with httpx.Client(base_url=url, trust_env=False, timeout=3) as probe:
        mode = probe.get("/v1/navigation/context").raise_for_status().json()["mode"]
        source = probe.get("/v1/state").raise_for_status().json()["source"]
    if (mode, source) != ("MOCK", "MOCK"):
        raise SystemExit("both endpoints must be MOCK")
    args.database.touch(exist_ok=False, mode=0o600)   # 새 DB 만
    client = HttpMissionClient(url, transport=httpx.AsyncHTTPTransport(trust_env=False))
    app = create_app(db_path=args.database, client=client, run_mode="MOCK",
                     waypoints_file=ROOM / "waypoints.json", map_file=ROOM / "map.yaml")
    uvicorn.run(app, host="127.0.0.1", port=args.port)


if __name__ == "__main__":
    main()
