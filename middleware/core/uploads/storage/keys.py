"""Shared aiohttp AppKey definitions for storage & middleware security wiring."""
from __future__ import annotations

from typing import Any, Callable

from aiohttp import web

SECURITY_CONFIG_KEY: web.AppKey[Callable[[], dict[str, Any]]] = web.AppKey(
    "hc_security_config", Callable
)
AUTH_TOKEN_PROVIDER_KEY: web.AppKey[Callable[[], str]] = web.AppKey(
    "hc_auth_token_provider", Callable
)
