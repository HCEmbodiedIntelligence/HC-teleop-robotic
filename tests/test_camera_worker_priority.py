"""Unit tests for WebRTC camera worker nice priority resolution and fallback."""

from __future__ import annotations

from unittest.mock import patch

from middleware.core.media.camera_process import (
    _apply_camera_worker_priority,
    _resolve_camera_worker_nice,
)


def test_camera_worker_nice_uses_minus_two_when_partitioned(monkeypatch) -> None:
    monkeypatch.delenv("HC_WEBRTC_NICE", raising=False)
    monkeypatch.setenv("HC_TOPOLOGY_ACTIVE", "1")
    monkeypatch.delenv("HC_MEDIA_CPUS", raising=False)
    assert _resolve_camera_worker_nice() == -2

    monkeypatch.delenv("HC_TOPOLOGY_ACTIVE", raising=False)
    monkeypatch.setenv("HC_MEDIA_CPUS", "8-11")
    assert _resolve_camera_worker_nice() == -2


def test_camera_worker_nice_uses_five_when_unpartitioned(monkeypatch) -> None:
    monkeypatch.delenv("HC_WEBRTC_NICE", raising=False)
    monkeypatch.delenv("HC_TOPOLOGY_ACTIVE", raising=False)
    monkeypatch.delenv("HC_MEDIA_CPUS", raising=False)
    assert _resolve_camera_worker_nice() == 5

    monkeypatch.setenv("HC_MEDIA_CPUS", "off")
    assert _resolve_camera_worker_nice() == 5


def test_camera_worker_nice_respects_env_override_and_clamps(monkeypatch) -> None:
    monkeypatch.setenv("HC_WEBRTC_NICE", "-4")
    assert _resolve_camera_worker_nice() == -4

    monkeypatch.setenv("HC_WEBRTC_NICE", "-99")
    assert _resolve_camera_worker_nice() == -10

    monkeypatch.setenv("HC_WEBRTC_NICE", "99")
    assert _resolve_camera_worker_nice() == 19


def test_apply_camera_worker_priority_falls_back_to_zero_not_five(monkeypatch) -> None:
    monkeypatch.delenv("HC_WEBRTC_NICE", raising=False)
    monkeypatch.setenv("HC_TOPOLOGY_ACTIVE", "1")
    calls = []

    def fake_nice(delta: int) -> int:
        calls.append(delta)
        if delta == 0:
            return 0
        if delta == -2:
            raise PermissionError("RLIMIT_NICE too low")
        return delta

    with patch("os.nice", side_effect=fake_nice):
        assert _apply_camera_worker_priority() == 0
    assert calls == [0, -2, 0]
