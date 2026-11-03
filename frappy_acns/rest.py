#!/usr/bin/env python
# *****************************************************************************
# This program is free software; you can redistribute it and/or modify it under
# the terms of the GNU General Public License as published by the Free Software
# Foundation; either version 2 of the License, or (at your option) any later
# version.
#
# This program is distributed in the hope that it will be useful, but WITHOUT
# ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS
# FOR A PARTICULAR PURPOSE.  See the GNU General Public License for more
# details.
#
# You should have received a copy of the GNU General Public License along with
# this program; if not, write to the Free Software Foundation, Inc.,
# 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
#
# Module authors:
#   Oliver Paull <oliverp@ansto.gov.au>
# *****************************************************************************

from frappy.core import Communicator, Command, Property, Parameter, StringType, FloatRange, BoolType
from frappy.errors import BadValueError, CommunicationFailedError, ConfigError
import json
import requests, threading
from typing import Any
from urllib.parse import urljoin


class HTTPStatusError(CommunicationFailedError):
    """The server answered, but with an HTTP error status (4xx or 5xx).

    The reply is kept on the exception, so callers can look inside it:

      exc.status_code   e.g. 400
      exc.body          the decoded JSON reply, or the raw text if it was not JSON

    (SECoPError stores keyword arguments as attributes, so nothing else is
    needed here.) SECoP clients still see a plain CommunicationFailed error.
    """


class RestIO(Communicator):
    uri = Property("""address of the REST server

                   one of the following:

                   - ``http://<host>[:<port>]`` or ``https://<host>[:<port>]``

                   - ``tcp://<host>:<port>``, treated as ``http://``
                   """, datatype=StringType())

    base_url = Parameter('Base URL of the REST API, built from uri',
                         datatype=StringType(),
                         default='')

    is_connected = Parameter('connection state', datatype=BoolType(), readonly=False, default=False,
                             update_unchanged='never')

    timeout = Parameter(
        "HTTP request timeout",
        datatype=FloatRange(
            0.1,
            300,
            unit="s",
        ),
        readonly=False,
        default=5.0,
    )

    verify_tls = Parameter(
        "Verify HTTPS server certificates",
        datatype=BoolType(),
        readonly=False,
        default=True,
    )

    # Properties with export=False, so SECoP clients can never read them.
    username = Property(
        "HTTP basic-authentication username",
        datatype=StringType(),
        default="",
        export=False,
    )

    password = Property(
        "HTTP basic-authentication password",
        datatype=StringType(),
        default="",
        export=False,
    )

    def initModule(self):
        super().initModule()

        # Accept http:// and https://, and tcp://host:port for older cfg files.
        scheme, _, address = self.uri.partition('://')
        if scheme == 'tcp':
            scheme = 'http'
        if scheme not in ('http', 'https') or not address:
            raise ConfigError(
                f'uri must look like http://<host>[:<port>], not {self.uri!r}'
            )
        # The trailing '/' makes urljoin() in _make_url() append paths
        # rather than replace the last part of the URL.
        self.base_url = f"{scheme}://{address.rstrip('/')}/"

        self._lock = threading.RLock()

        self._session = requests.Session()
        self._connected = False

        self._session.headers.update({
            "Accept": "application/json",
            "User-Agent": "Frappy-RestIO/1.0",
        })
        # Ignore the http_proxy/no_proxy environment variables. The ANSTO
        # no_proxy=10.* is not understood by requests, so without this every
        # request to a 10.x device would go to the web proxy.
        self._session.trust_env = False

        if self.username:
            self._session.auth = (
                self.username,
                self.password,
            )

        self.log.info(
            "REST communicator configured for %s",
            self.base_url,
        )

    def shutdownModule(self):
        session = getattr(self, "_session", None)

        if session is not None:
            session.close()

        self._connected = False
        super().shutdownModule()

    def read_is_connected(self):
        """Return whether the most recent REST request succeeded."""

        return self._connected

    def _make_url(self, path: str) -> str:
        ''' Combine base URL and API path'''
        return urljoin(
            self.base_url,
            path.lstrip("/")
        )

    def request(self, method: str, path: str, *,
                params: dict[str, Any] | None = None,
                data: dict[str, Any] | None = None,
                json_body: Any | None = None,
                headers: dict[str, Any] | None = None,
                expected_status: int | tuple[int, ...] | None = None):
        ''' Send a valid HTTP request and get a Response object'''

        url = self._make_url(path)

        # comlog: '>' for what is sent, '<' for what comes back, as in StringIO.
        # Shown when frappy-server runs with -v.
        if json_body is not None:
            self.comLog('> %s %s %s', method, url, json.dumps(json_body))
        else:
            self.comLog('> %s %s', method, url)

        with self._lock:
            try:
                response = self._session.request(
                    method=method,
                    url=url,
                    params=params,
                    data=data,
                    json=json_body,
                    headers=headers,
                    timeout=float(self.timeout),
                    verify=bool(self.verify_tls)
                )

            except requests.Timeout as exc:
                self._connected = False

                raise CommunicationFailedError(
                    f'Request timed out. {method} {url} in {self.timeout} s.'
                ) from exc

            except requests.ConnectionError as exc:
                self._connected = False

                raise CommunicationFailedError(
                    f'No connection to REST API at {self.base_url}'
                ) from exc

            except requests.RequestException as exc:
                self._connected = False

                raise CommunicationFailedError(
                    f'REST request failed. {method} {url}: {exc}'
                ) from exc

        # The server answered, so it is reachable, even if the answer is an
        # HTTP error below.
        self._connected = True

        self.comLog('< %d %s', response.status_code, response.text[:500])

        if expected_status is None:
            ok = response.ok    # any 2xx or 3xx
        else:
            if isinstance(expected_status, int):
                expected_status = (expected_status,)
            ok = response.status_code in expected_status

        if not ok:
            raise HTTPStatusError(
                self._format_http_error(
                    method,
                    url,
                    response,
                ),
                status_code=response.status_code,
                body=self._decode_body(response),
            )

        # A successful DELETE, PUT, or POST may legitimately return no body.
        if response.status_code == 204 or not response.content:
            return None

        content_type = response.headers.get(
            "Content-Type",
            "",
        ).lower()

        if "json" in content_type:
            try:
                result = response.json()
            except requests.JSONDecodeError as exc:
                raise CommunicationFailedError(
                    f"REST API returned invalid JSON for "
                    f"{method} {url}: {response.text[:500]!r}"
                ) from exc
        else:
            # Some poorly configured APIs return JSON with text/plain.
            try:
                result = response.json()
            except requests.JSONDecodeError:
                result = response.text

        return result

    @staticmethod
    def _decode_body(response: requests.Response) -> Any:
        """The reply body as JSON if possible, else as text (for error replies)."""
        try:
            return response.json()
        except requests.JSONDecodeError:
            return response.text

    @staticmethod
    def _format_http_error(
        method: str,
        url: str,
        response: requests.Response,
    ) -> str:
        body = response.text.strip()

        if len(body) > 500:
            body = body[:500] + "..."

        return (
            f"REST API returned HTTP "
            f"{response.status_code} for "
            f"{method} {url}: {body!r}"
        )

    def get(
        self,
        path: str,
        *,
        params: dict[str, Any] | None = None,
    ) -> Any:
        return self.request(
            "GET",
            path,
            params=params,
            expected_status=200,
        )

    def post(
        self,
        path: str,
        *,
        json_body: Any = None,
    ) -> Any:
        return self.request(
            "POST",
            path,
            json_body=json_body,
            expected_status=(200, 201, 202, 204),
        )

    def put(
        self,
        path: str,
        *,
        json_body: Any = None,
    ) -> Any:
        return self.request(
            "PUT",
            path,
            json_body=json_body,
            expected_status=(200, 201, 202, 204),
        )

    def patch(
        self,
        path: str,
        *,
        json_body: Any = None,
    ) -> Any:
        return self.request(
            "PATCH",
            path,
            json_body=json_body,
            expected_status=(200, 202, 204),
        )

    def delete(self, path: str) -> Any:
        return self.request(
            "DELETE",
            path,
            expected_status=(200, 202, 204),
        )

    @Command(StringType(), result=StringType())
    def communicate(self, command):
        """send 'GET <path>' and return the reply as JSON text (for debugging)

        e.g. 'GET /iolink/v1/devices'. Only GET is allowed, so a SECoP client
        can look at the server but never change anything on it.
        Drivers call get(), post(), ... directly instead.
        """
        # Communicator.communicate is a SECoP command taking and returning a
        # string, so this keeps that signature.
        method, _, path = command.strip().partition(' ')
        if method.upper() != 'GET' or not path.strip():
            raise BadValueError("expected 'GET <path>'")
        return json.dumps(self.get(path.strip()))

