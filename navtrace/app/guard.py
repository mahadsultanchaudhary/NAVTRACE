"""Host and Origin checks for the local service (decisions.md, Batch 2 known limitations).

The service listens on 127.0.0.1 only, but a web page on another site can still try to reach it
through the developer's browser (DNS rebinding, cross-site form posts). Two checks stop that:

- Host: every request must carry `127.0.0.1:<port>` or `localhost:<port>`, with the server's port.
- Origin: when a request changes state (POST, PUT, DELETE, PATCH), an Origin header, if present,
  must be `http://127.0.0.1:<port>` or `http://localhost:<port>`. `Origin: null` is rejected.
  A `Sec-Fetch-Site: cross-site` header on a state-changing request is rejected too.

A request without an Origin header (curl, tests) passes the Origin check; it still needs a valid
Host. This is not authentication. Any program on this machine can still call the API.
"""

from __future__ import annotations

import json
from collections.abc import Awaitable, Callable, MutableMapping
from typing import Any

STATE_CHANGING = frozenset({"POST", "PUT", "DELETE", "PATCH"})
LOCAL_NAMES = ("127.0.0.1", "localhost")

Scope = MutableMapping[str, Any]
Receive = Callable[[], Awaitable[MutableMapping[str, Any]]]
Send = Callable[[MutableMapping[str, Any]], Awaitable[None]]


def allowed_hosts(port: int) -> frozenset[str]:
    return frozenset(f"{name}:{port}" for name in LOCAL_NAMES)


def allowed_origins(port: int) -> frozenset[str]:
    return frozenset(f"http://{name}:{port}" for name in LOCAL_NAMES)


def host_ok(host: str | None, port: int) -> bool:
    return host is not None and host.strip().lower() in allowed_hosts(port)


def origin_ok(origin: str | None, port: int) -> bool:
    """True when there is no Origin header or it is one of this server's own origins."""
    return origin is None or origin.strip().lower() in allowed_origins(port)


def check_request(method: str, host: str | None, origin: str | None, sec_fetch_site: str | None, port: int) -> str | None:
    """Return a reason when the request must be rejected, else None."""
    if not host_ok(host, port):
        return "The Host header is not this NAVTRACE server (expected 127.0.0.1 or localhost with the server port)."
    if method.upper() in STATE_CHANGING:
        if not origin_ok(origin, port):
            return "The Origin of this request is not this NAVTRACE server, so the change was refused."
        if (sec_fetch_site or "").strip().lower() == "cross-site":
            return "This request was sent from another site, so the change was refused."
    return None


class HostOriginGuard:
    """Pure ASGI middleware. Rejected requests get HTTP 403 and never reach a route."""

    def __init__(self, app: Callable[[Scope, Receive, Send], Awaitable[None]], port: int):
        self.app = app
        self.port = port

    async def __call__(self, scope: Scope, receive: Receive, send: Send) -> None:
        if scope["type"] not in ("http", "websocket"):
            await self.app(scope, receive, send)
            return
        headers: dict[str, str] = {}
        for k, v in scope.get("headers", []):
            headers.setdefault(k.decode("latin-1").lower(), v.decode("latin-1"))
        method = "GET" if scope["type"] == "websocket" else scope.get("method", "GET")
        reason = check_request(method, headers.get("host"), headers.get("origin"), headers.get("sec-fetch-site"), self.port)
        if scope["type"] == "websocket" and reason is None and not origin_ok(headers.get("origin"), self.port):
            reason = "The Origin of this connection is not this NAVTRACE server."
        if reason is None:
            await self.app(scope, receive, send)
            return
        if scope["type"] == "websocket":
            await send({"type": "websocket.close", "code": 1008})
            return
        body = json.dumps({"ok": False, "issues": [{"code": "request_refused", "reason": reason, "field": "", "path": ""}]}).encode()
        await send({"type": "http.response.start", "status": 403,
                    "headers": [(b"content-type", b"application/json"), (b"content-length", str(len(body)).encode())]})
        await send({"type": "http.response.body", "body": body})
