"""Optional shared-token authentication for the HTTP/WebSocket API.

Disabled unless the RADARSENSE_TOKEN environment variable is set, so the
existing trusted-LAN workflow is unchanged.  When set, /api/* (except
/api/health) and /ws/* require either an ``Authorization: Bearer <token>``
header or a ``?token=<token>`` query parameter (the query form exists for
the camera MJPEG stream and WebSockets, which cannot set headers from a
browser).  The bundled frontend does not send a token yet; enabling this
protects script/API access and will make the web UI fail to load data
until the frontend learns to pass the token.
"""
import hmac
import os

ENV_VAR = "RADARSENSE_TOKEN"


def configured_token():
    token = os.getenv(ENV_VAR, "").strip()
    return token or None


def token_authorized(expected, authorization=None, query_token=None):
    """Constant-time check of a presented token against the configured one.

    ``expected=None`` means authentication is disabled and everything is
    allowed.  Pure function so it can be unit-tested without the app.
    """
    if not expected:
        return True
    presented = None
    if authorization:
        scheme, _, value = authorization.partition(" ")
        if scheme.lower() == "bearer" and value.strip():
            presented = value.strip()
    if presented is None and query_token:
        presented = query_token
    if not presented:
        return False
    return hmac.compare_digest(presented, expected)
