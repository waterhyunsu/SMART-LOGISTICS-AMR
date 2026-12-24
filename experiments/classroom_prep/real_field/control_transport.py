"""Opt-in server-side transport for E's HttpNavigationClient, never a browser proxy."""
import re

import httpx


_ROOT = '/v1/navigation'
_COMMAND = _ROOT + '/commands'
_ID = r'[A-Za-z0-9_-]{1,64}'


class FieldTransport(httpx.AsyncBaseTransport):
    """Bind one server process to one loopback session and one expected mode.

    The owner fixes mode, revision and a random token for the lifetime of serve().
    After a successful handshake, get/cancel need no further readiness check.
    """

    def __init__(self, port, token, *, mode, revision):
        if (type(port) is not int or not 0 < port <= 65535
                or not isinstance(token, str) or not re.fullmatch('[0-9a-f]{64}', token)
                or mode not in ('REAL', 'BENCH')
                or not isinstance(revision, str) or not revision.strip()):
            raise ValueError('invalid field session')
        self.base_url = f'http://127.0.0.1:{port}'
        self._mode = mode
        self._revision = revision
        self._session = httpx.AsyncClient(
            base_url=self.base_url, headers={'Authorization': 'Bearer ' + token},
            trust_env=False, follow_redirects=False, timeout=2.)
        self._verified = False

    async def aclose(self):
        await self._session.aclose()

    async def handle_async_request(self, request):
        # Never forward arbitrary headers, query strings, addresses or paths.
        url = request.url
        method = request.method
        path = url.path
        if (str(url) != self.base_url + path
                or not ((method == 'GET' and (path == _ROOT + '/context'
                                              or re.fullmatch(_COMMAND + '/' + _ID, path)))
                        or (method == 'POST' and (path == _COMMAND
                            or re.fullmatch(_COMMAND + '/' + _ID + '/cancel', path))))):
            raise httpx.RequestError('invalid field API route')

        body = await request.aread()
        submit = method == 'POST' and path == _COMMAND
        if (not submit and body) or (submit and request.headers.get('content-type') != 'application/json'):
            raise httpx.RequestError('invalid field API input')

        context = path == _ROOT + '/context'
        if context or not self._verified:
            self._verified = False
            response = await self._session.get(_ROOT + '/context')
            if response.status_code != 200:
                raise httpx.RequestError('field handshake failed')
            try:
                data = response.json()
            except ValueError:
                raise httpx.RequestError('invalid field context') from None
            if (not isinstance(data, dict) or data.get('mode') != self._mode
                    or data.get('map_revision') != self._revision):
                raise httpx.RequestError('field mode or revision mismatch')
            self._verified = True
        if not context:
            response = await self._session.request(
                method, path, content=body,
                headers={'Content-Type': 'application/json'} if submit else {})
        if response.status_code not in (200, 404, 409, 422):
            raise httpx.RequestError('field response unconfirmed')
        # A new response keeps the authenticated request and its headers private.
        return httpx.Response(response.status_code, content=response.content,
                              headers={'content-type': 'application/json', 'cache-control': 'no-store'})
