import json
import os
import socket
import time
from types import SimpleNamespace

import pytest

from middleware.platform_device.agent import settings
from middleware.platform_device.bench import frame
from middleware.platform_device.input import InputWindow
from middleware.platform_device.sink import native_packet
from tools.runtime.original_gateway_observation import OriginalGateway


def test_original_observation_cannot_enable_live_or_another_ros_sink(tmp_path):
    path = tmp_path / "device.json"
    cfg = dict(name="test", base_url="http://127.0.0.1", video_source="gateway",
               observation_socket=str(tmp_path / "observation.sock"))
    path.write_text(json.dumps(cfg))
    assert settings(path)["observation_socket"] == cfg["observation_socket"]
    for forbidden in [dict(mode="live"), dict(observation_domain=218), dict(observation_socket="relative")]:
        path.write_text(json.dumps({**cfg, **forbidden}))
        with pytest.raises(ValueError):
            settings(path)


def test_gateway_bridge_rejects_another_owner_and_loses_output_when_proof_expires(tmp_path, monkeypatch):
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(("127.0.0.1", 0))
    receiver.settimeout(0.1)
    bridge = OriginalGateway(tmp_path, SimpleNamespace(pid=os.getpid(), poll=lambda: None),
                             receiver.getsockname()[1], tmp_path / "server.py")
    first = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    extra = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    try:
        first.connect(str(bridge.path))
        bridge.run_once()
        assert not bridge.alive()
        extra.connect(str(bridge.path))
        bridge.run_once()
        assert extra.recv(1024) == b""
        window = InputWindow(100, 180)
        window.arm()
        payload = window.sample(frame("test", 1, time.monotonic() * 1000), "hc-pico-v2")
        monkeypatch.setattr(bridge, "alive", lambda: True)
        bridge.state = {"ready": True}
        bridge.next_check = time.monotonic() + 3
        first.send(native_packet(payload, 1))
        bridge.run_once()
        assert receiver.recv(1024).startswith(b"PICO")
        monkeypatch.setattr(bridge, "alive", lambda: False)
        first.send(native_packet(payload, 2))
        bridge.run_once()
        with pytest.raises(socket.timeout):
            receiver.recv(1024)
    finally:
        bridge.close()
        first.close()
        extra.close()
        receiver.close()
