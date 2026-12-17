"""HTTP interface for the local, ROS-free navigation mock."""
import json
import sqlite3

from aiohttp import web

from .navigation_commands import NavigationError, validate_command, validate_command_id


_ERRORS = {404: 'not_found', 409: 'conflict', 422: 'invalid_input', 503: 'unconfirmed'}


def _response(body, status=200):
    return web.json_response(body, status=status, headers={'Cache-Control': 'no-store'})


@web.middleware
async def _contract(request, handler):
    try:
        if request.query:
            raise NavigationError(422, 'invalid_request')
        return await handler(request)
    except NavigationError as exc:
        status, reason = exc.status, exc.reason
    except web.HTTPRequestEntityTooLarge:
        status, reason = 422, 'invalid_request'
    except (sqlite3.Error, OSError):
        status, reason = 503, 'result_unknown'
    return _response({'error': _ERRORS[status], 'reason': reason}, status)


def _unique_object(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise NavigationError(422, 'invalid_request')
    return obj


def _reject_nonfinite(value):
    raise NavigationError(422, 'invalid_request')


async def _command(request):
    if len(request.headers.getall('Content-Type', ())) != 1:
        raise NavigationError(422, 'invalid_request')
    charset = (request.charset or 'utf-8').lower()
    if request.content_type.lower() != 'application/json' or charset != 'utf-8':
        raise NavigationError(422, 'invalid_request')
    try:
        text = (await request.read()).decode('utf-8')
        body = json.loads(text, object_pairs_hook=_unique_object, parse_constant=_reject_nonfinite)
    except (ValueError, RecursionError) as exc:
        raise NavigationError(422, 'invalid_request') from exc
    if not isinstance(body, dict) or body.keys() != {'command_id', 'waypoint_id', 'map_revision'}:
        raise NavigationError(422, 'invalid_request')
    validate_command(**body)
    return body


async def _require_empty(request):
    if await request.read():
        raise NavigationError(422, 'invalid_request')


def make_app(service):
    """Create an application without opening a listener."""
    app = web.Application(middlewares=[_contract])

    async def context(request):
        await _require_empty(request)
        return _response(service.context())

    async def submit(request):
        body = await _command(request)
        return _response(service.submit(**body))

    async def get(request):
        await _require_empty(request)
        command_id = validate_command_id(request.match_info['command_id'])
        return _response(service.get(command_id))

    async def cancel(request):
        await _require_empty(request)
        command_id = validate_command_id(request.match_info['command_id'])
        return _response(service.cancel(command_id))

    commands = '/v1/navigation/commands'
    app.router.add_get('/v1/navigation/context', context, allow_head=False)
    app.router.add_post(commands, submit)
    app.router.add_get(commands + '/{command_id}', get, allow_head=False)
    app.router.add_post(commands + '/{command_id}/cancel', cancel)
    return app
