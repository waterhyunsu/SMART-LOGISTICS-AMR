"""E ↔ A 사이 시험용 HTTP 중계기 (응답 유실·지연 재현). 시험 전용, 운영에 쓰지 않는다.

python3 lossy_proxy.py <listen_port> <a_port>
POST /__proxy  {"drop": ["nav_submit"|"nav_cancel"|"run"|"handoff"|"jobs"], "delay": 초, "down": bool, "fail": [경로 일부]}
  drop  : 해당 요청을 A 에 전달·처리시킨 뒤 응답을 버린다 (E 쪽에서는 시간 초과)
  delay : 모든 응답을 늦춘다
  down  : A 에 전달하지 않고 연결 오류처럼 끊는다
  fail  : 경로에 이 문자열이 들어간 GET 만 A 에 보내지 않고 503 (예: "/v1/navigation/context" — 상세 조회만 실패)
GET  /__proxy  → 설정과 경로별 전달 횟수
"""
import asyncio
import sys

from aiohttp import ClientSession, web

LISTEN, A_PORT = int(sys.argv[1]), int(sys.argv[2])
CFG = {"drop": [], "delay": 0.0, "down": False, "fail": []}
COUNT = {}


def kind(method, path):
    if method == "POST" and path == "/v1/navigation/commands":
        return "nav_submit"
    if method == "POST" and path.endswith("/cancel"):
        return "nav_cancel"
    if method == "POST" and path == "/v1/run":
        return "run"
    if method == "POST" and path == "/v1/handoffs":
        return "handoff"
    if method == "POST" and path == "/v1/jobs":
        return "jobs"
    return None


async def control(request):
    if request.method == "POST":
        CFG.update(await request.json())
    return web.json_response({"cfg": CFG, "count": COUNT})


async def forward(request):
    if CFG["down"]:
        request.transport.close()          # 연결만 끊음 (A 에 닿지 않음)
        await asyncio.sleep(10)
    if request.method == "GET" and any(f in request.path for f in CFG.get("fail") or []):
        return web.json_response({"error": "unavailable", "reason": "proxy_fail"}, status=503)
    k = kind(request.method, request.path)
    COUNT[f"{request.method} {request.path}"] = COUNT.get(f"{request.method} {request.path}", 0) + 1
    body = await request.read()
    async with request.app["s"].request(request.method, f"http://127.0.0.1:{A_PORT}{request.path_qs}", data=body or None,
                                        headers={"Content-Type": request.headers.get("Content-Type", "application/json")}) as r:
        data, status, ctype = await r.read(), r.status, r.headers.get("Content-Type", "application/json")
    if k and k in CFG["drop"]:
        COUNT["dropped"] = COUNT.get("dropped", 0) + 1
        await asyncio.sleep(8)             # A 는 처리했지만 E 는 응답을 못 받음 (E NAV_TIMEOUT 3초)
        request.transport.close()
        return web.Response(status=599)
    if CFG["delay"]:
        await asyncio.sleep(CFG["delay"])
    return web.Response(body=data, status=status, headers={"Content-Type": ctype})


async def setup(app):
    app["s"] = ClientSession()
    yield
    await app["s"].close()


app = web.Application()
app.cleanup_ctx.append(setup)
app.router.add_route("*", "/__proxy", control)
app.router.add_route("*", "/{tail:.*}", forward)
web.run_app(app, host="127.0.0.1", port=LISTEN, print=None)
