"""Shared HTTP call, JSON parsing, and StorageError mapping helpers for providers."""
from __future__ import annotations

import time
from typing import Any, Callable

import requests

from ..base import StorageError


def http_call(
    request_fn: Callable[..., requests.Response],
    *args: Any,
    error_code: str,
    error_label: str,
    retries: int = 0,
    backoff_sec: float = 0.25,
    **kwargs: Any,
) -> requests.Response:
    """Invoke a requests callable, retrying transient RequestException up to `retries` times."""
    attempt = 0
    while True:
        try:
            return request_fn(*args, **kwargs)
        except requests.RequestException as exc:
            if attempt >= retries:
                raise StorageError(
                    error_code, f"{error_label}：{exc}", retryable=True
                ) from exc
            time.sleep(backoff_sec * (attempt + 1))
            attempt += 1


def request_json(
    request_fn: Callable[..., requests.Response],
    *args: Any,
    error_code: str,
    error_label: str,
    default: Any = None,
    retries: int = 0,
    **kwargs: Any,
) -> tuple[requests.Response, Any]:
    """Perform an HTTP call and safely parse JSON response body."""
    resp = http_call(
        request_fn,
        *args,
        error_code=error_code,
        error_label=error_label,
        retries=retries,
        **kwargs,
    )
    if not getattr(resp, "content", b""):
        return resp, {} if default is None else default
    try:
        return resp, resp.json()
    except Exception as exc:
        if default is not None:
            return resp, default
        raise StorageError(
            error_code, f"{error_label}（响应解析失败）：{exc}", retryable=True
        ) from exc


def raise_for_http_error(
    resp: requests.Response,
    *,
    prefix: str,
    label: str,
    detail: str = "",
    auth_code: str | None = None,
    auth_message: str = "",
) -> None:
    """Map HTTP >= 400 status codes to StorageError consistently."""
    if resp.status_code < 400:
        return
    if auth_code and resp.status_code in (401, 403):
        raise StorageError(
            auth_code,
            auth_message or f"{label}（HTTP {resp.status_code}）",
            status=resp.status_code,
        )
    suffix = f"：{detail}" if detail else ""
    retryable = resp.status_code in (408, 429) or resp.status_code >= 500
    raise StorageError(
        f"{prefix}_HTTP_{resp.status_code}",
        f"{label}（HTTP {resp.status_code}）{suffix}",
        retryable=retryable,
    )
