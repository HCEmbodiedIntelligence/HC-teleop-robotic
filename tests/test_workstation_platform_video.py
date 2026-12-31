import concurrent.futures
import http.client
import json
import socket
import threading
import time

import pytest

from windows_client.bridge import BrowserBridge, Receiver
from windows_client.platform_video import CAMERAS, PlatformVideo
from middleware.core.protocol import DISCOVERY_REQUEST, RELEASE_REQUEST
from tests.test_workstation_lan import packet


def call(host, port, method, path, body=None, headers=None, source=None):
    conn = http.client.HTTPConnection(host, port, timeout=3, source_address=(source, 0) if source else None)
    try:
        conn.request(method, path, json.dumps(body) if body is not None else None, headers or {})
        response = conn.getresponse()
        return response.status, json.loads(response.read())
    finally:
        conn.close()


def test_pico_offers_and_receiver_reports_are_scoped_to_paired_session():
    video = PlatformVideo("127.0.0.2", "127.0.0.1", port=0)
    receiver = Receiver(platform_video=video)
    assert receiver.snapshot()["pico_video"]
    assert receiver.lan is None
    video.start(receiver)
    video.attach("127.0.0.2", "127.0.0.1", time.perf_counter() + 10)
    server = video.server
    site = "https://example.test"
    bridge = BrowserBridge(receiver, site, port=0)
    threading.Thread(target=bridge.serve_forever, kwargs={"poll_interval": .02}, daemon=True).start()

    def browser(path, data, grant, origin=site):
        return call("127.0.0.1", bridge.server_port, "POST", path, data,
                    {"Authorization": "Bearer " + grant, "Origin": origin, "Content-Type": "application/json"})

    def pico(method, path, data=None):
        return call("127.0.0.1", server.server_port, method, path, data, source=video.headset)

    pool = concurrent.futures.ThreadPoolExecutor(max_workers=3)
    try:
        assert pico("GET", "/api/status")[1]["vr"]["fresh"] is False
        assert call("127.0.0.1", server.server_port, "GET", "/api/camera/status")[0] == 403
        assert pico("GET", "/api/camera/status")[1]["streams"] == []
        code, response = browser("/pair", {}, bridge.issue())
        assert code == 200
        grant = response["grant"]
        start = {"session_id": "session-a", "cameras": list(CAMERAS)}
        assert browser("/video/start", start, grant, "https://other.test")[0] == 403
        assert browser("/video/start", start, "stale")[0] == 401
        assert browser("/video/start", start, grant)[0] == 409
        stream = http.client.HTTPConnection("127.0.0.1", bridge.server_port, timeout=3)
        stream.request("GET", "/stream", headers={"Authorization": "Bearer " + grant, "Origin": site})
        stream_response = stream.getresponse()
        assert stream_response.status == 200
        code, response = browser("/video/start", start, grant)
        assert code == 200
        auth = {"session_id": start["session_id"], "binding": response["binding"]}
        streams = pico("GET", "/api/camera/status")[1]["streams"]
        assert [v["id"] for v in streams] == list(CAMERAS)
        offer = {"type": "offer", "sdp": "v=0\r\n"}
        answer = {"type": "answer", "sdp": "v=0\r\n"}
        futures = {cam: pool.submit(pico, "POST", "/offer/" + cam, offer) for cam in CAMERAS}
        offers = []
        deadline = time.monotonic() + 2
        while len(offers) < 3 and time.monotonic() < deadline:
            offers.extend(browser("/video/poll", auth, grant)[1]["offers"])
            time.sleep(.01)
        assert len(offers) == 3
        for item in offers:
            assert item["offer"] == offer
            payload = {**auth, "id": item["id"], "answer": answer}
            assert browser("/video/answer", {**payload, "binding": "expired"}, grant)[0] == 409
            assert browser("/video/answer", payload, grant)[0] == 200
            assert browser("/video/answer", payload, grant)[0] == 409
            assert futures[item["camera_id"]].result() == (200, {**answer, "telemetry_session_id": item["id"]})
            report = {"session_id": item["id"], "sequence": 1, "sample_ms": 50, "stats_id": "video",
                      "frames_received": 4, "frames_decoded": 3}
            path = "/api/webrtc/receiver/" + item["camera_id"]
            assert pico("POST", path, {**report, "session_id": "old"})[0] == 400
            assert pico("POST", path, report) == (200, {"accepted": True})
        local = call("127.0.0.1", bridge.server_port, "GET", "/workstation/video-status")[1]
        assert [s["receiver_frames_received"] for s in local["streams"]] == [4, 4, 4]
        assert all(s["receiver_reported"] for s in pico("GET", "/api/camera/status")[1]["streams"])
        assert browser("/video/poll", auth, grant)[1]["offers"] == []
        waiting = pool.submit(pico, "POST", "/offer/head", offer)
        assert browser("/video/stop", auth, grant)[0] == 200
        assert waiting.result()[0] == 503
        assert browser("/video/poll", auth, grant)[0] == 409
        assert browser("/video/start", start, grant)[0] == 200
        assert browser("/pair", {}, bridge.issue())[0] == 200
        assert browser("/video/start", start, grant)[0] == 401
        stream_response.close()
        stream.close()
        assert not video.binding
    finally:
        bridge.stop()
        video.close()
        pool.shutdown()


def test_binding_expiry_and_wrong_camera_set():
    video = PlatformVideo("127.0.0.2", "127.0.0.1")
    body = {"session_id": "session", "cameras": list(CAMERAS)}
    assert video.browser("/video/start", {**body, "cameras": ["head"]})[0] == 400
    binding = video.browser("/video/start", body)[1]["binding"]
    video.until = time.monotonic() - 1
    assert video.browser("/video/poll", {"session_id": "session", "binding": binding})[0] == 409
    assert video.request("POST", "/offer/head", b"{}")[0] == 503
    with pytest.raises(ValueError):
        Receiver(lan=object(), platform_video=video)

def test_interface_discovery_lease_transfer_and_headless_preview():
    from contextlib import ExitStack

    def wait_for(check):
        deadline = time.monotonic() + 2
        while not check() and time.monotonic() < deadline:
            time.sleep(.01)
        assert check()

    with ExitStack() as sockets:
        pico, other, pose, discovery = [sockets.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
                                        for _ in range(4)]
        for sock, ip in ((pico, "127.0.0.2"), (other, "127.0.0.3"), (pose, "127.0.0.1"),
                         (discovery, "127.0.0.1")):
            sock.bind((ip, 0))
            sock.settimeout(.2)
        local_pose, local_discovery = pose.getsockname(), discovery.getsockname()
        pose.close()
        discovery.close()
        video = PlatformVideo(local_ip="127.0.0.1", port=0)
        receiver = Receiver(local_pose[1], local_discovery[1], platform_video=video)
        video.start(receiver)
        receiver.start()
        start = {"session_id": "paired", "cameras": list(CAMERAS)}
        binding = video.browser("/video/start", start)[1]["binding"]
        auth = {"session_id": "paired", "binding": binding}
        try:
            assert receiver.snapshot()["pico_video"] and video.server is None
            assert video.browser("/video/poll", auth) == (200, {"offers": [], "headset_generation": 0})
            def discover(sock):
                for _ in range(10):
                    sock.sendto(DISCOVERY_REQUEST, local_discovery)
                    try:
                        reply, source = sock.recvfrom(512)
                        assert source == local_discovery
                        return reply
                    except socket.timeout:
                        pass
                pytest.fail("Discovery response missing")
            pico.sendto(packet(1), local_pose)
            expected = f"PICO_RECEIVER_V1|{local_pose[1]}".encode()
            assert discover(pico) == expected
            assert video.owner is None
            pico.sendto(b"malformed", local_pose)
            other.sendto(packet(1), local_pose)
            assert discover(pico) == expected
            assert video.owner is None
            pico.sendto(packet(2), local_pose)
            wait_for(lambda: video.owner == "127.0.0.2")
            http_port = video.server.server_port
            other.sendto(RELEASE_REQUEST, local_pose)
            assert discover(other).startswith(b"PICO_RECEIVER_BUSY|")
            assert receiver.snapshot()["pico_lease_end"] is None
            assert call("127.0.0.1", http_port, "GET", "/api/status", source="127.0.0.3")[0] == 403
            offer = {"type": "offer", "sdp": "v=0\r\n"}
            with concurrent.futures.ThreadPoolExecutor() as pool:
                pending = pool.submit(call, "127.0.0.1", http_port, "POST", "/offer/head", offer, None, "127.0.0.2")
                wait_for(lambda: bool(video.requests))
                job = video.browser("/video/poll", auth)[1]["offers"][0]
                pico.sendto(RELEASE_REQUEST, local_pose)
                assert pending.result(timeout=2)[0] == 503
            explicit = receiver.snapshot()["pico_lease_end"]
            assert (explicit["id"], explicit["reason"]) == (1, "release")
            assert 0 <= explicit["age_ms"] < 2000
            assert video.browser("/video/answer", {**auth, "id": job["id"], "error": True})[0] == 409
            assert call("127.0.0.1", http_port, "GET", "/api/status", source="127.0.0.2")[0] == 403
            assert discover(other) == expected
            other.sendto(packet(3), local_pose)
            wait_for(lambda: video.owner == "127.0.0.3")
            assert video.browser("/video/poll", auth)[1]["headset_generation"] == 1
            assert call("127.0.0.1", http_port, "GET", "/api/status", source="127.0.0.3")[0] == 200
            with receiver.changed:
                receiver.received -= 5
                video.owner_until -= 5
            wait_for(lambda: receiver.peer == "")
            assert call("127.0.0.1", http_port, "GET", "/api/status", source="127.0.0.3")[0] == 403
            assert video.browser("/video/poll", auth)[1]["headset_generation"] == 2
            timeout = receiver.snapshot()["pico_lease_end"]
            assert (timeout["id"], timeout["reason"]) == (2, "timeout")
            other.sendto(RELEASE_REQUEST, local_pose)
            assert discover(pico) == expected
            assert receiver.snapshot()["pico_lease_end"]["id"] == 2
        finally:
            receiver.close()
            video.close()


def test_ingress_interface_subnet_and_changed_hotspot(monkeypatch):
    from types import SimpleNamespace
    import ifaddr
    from windows_client.pico_network import headset_interface

    def interface(index, address):
        return SimpleNamespace(index=index, ips=[SimpleNamespace(ip=address, network_prefix=24, is_IPv4=True)])
    monkeypatch.setattr(ifaddr, "get_adapters", lambda: [interface(8, "192.0.2.1"), interface(9, "198.51.100.1")])
    assert headset_interface("192.0.2.25", 8) == "192.0.2.1"
    assert headset_interface("192.0.2.25", 9) is None
    assert headset_interface("198.51.100.25", 9) == "198.51.100.1"
    for peer in ("192.0.2.1", "192.0.2.255", "203.0.113.25", "224.0.0.1", "0.0.0.0"):
        assert headset_interface(peer, 8) is None
    assert headset_interface("192.0.2.25", 8, "198.51.100.1") is None

    # Use OS loopback addresses as two workstation interfaces without changing host networking.
    monkeypatch.setattr("windows_client.bridge.headset_interface",
                        lambda peer, index, pin: {8: "127.0.0.1", 9: "127.0.0.4"}[index])
    video = PlatformVideo(port=0)
    receiver = Receiver(platform_video=video)
    video.start(receiver)
    try:
        receiver.discover("127.0.0.2", 8)
        receiver.accept(packet(1), "127.0.0.2", 9, "127.0.0.4")
        assert not video.owner
        receiver.accept(packet(2), "127.0.0.2", 8, "127.0.0.1")
        assert video.server.server_address[0] == "127.0.0.1"
        assert video.client_lease("127.0.0.2", "127.0.0.4") is None
        receiver.release_peer("network_error")
        assert receiver.snapshot()["pico_lease_end"]["reason"] == "network_error"
        receiver.discover("127.0.0.3", 9)
        receiver.accept(packet(1), "127.0.0.3", 9, "127.0.0.4")
        assert video.server.server_address[0] == "127.0.0.4"
        assert video.client_lease("127.0.0.2", "127.0.0.1") is None
        assert video.client_lease("127.0.0.3", "127.0.0.4") == 1
    finally:
        receiver.close()
        video.close()


@pytest.mark.parametrize("endpoint", ["gateway", "workstation"])
def test_udp_discovery_with_high_descriptors(monkeypatch, endpoint):
    """Exercise real UDP sockets above FD_SETSIZE without opening 1024 files."""
    import sys

    from middleware.core.media.vr_gateway import VrGateway

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as client:
        client.bind(("127.0.0.1", 0))
        client.settimeout(.1)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as a, \
                socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as b:
            a.bind(("127.0.0.1", 0))
            b.bind(("127.0.0.1", 0))
            pose_port, discovery = a.getsockname()[1], b.getsockname()

        if sys.platform.startswith("linux"):
            import fcntl
            import resource

            # Platforms with a lower resource limit still exercise discovery.
            if resource.getrlimit(resource.RLIMIT_NOFILE)[0] >= 1030:
                original = socket.socket

                def high_socket(*args, **kwargs):
                    sock = original(*args, **kwargs)
                    if sock.type != socket.SOCK_DGRAM:
                        return sock
                    with sock:
                        return original(fileno=fcntl.fcntl(sock, fcntl.F_DUPFD_CLOEXEC, 1024))

                monkeypatch.setattr(socket, "socket", high_socket)

        if endpoint == "gateway":
            server = VrGateway(dict(listen_host="127.0.0.1", pose_port=pose_port,
                                    discovery_port=discovery[1], pose_timeout_ms=500),
                               lambda *_: None, lambda *_: None, lambda *_: None)
            close = server.stop
        else:
            server = Receiver(pose_port, discovery[1])
            close = server.close
        server.start()
        try:
            for _ in range(15):
                client.sendto(DISCOVERY_REQUEST, discovery)
                try:
                    reply, source = client.recvfrom(256)
                except socket.timeout:
                    continue
                assert source == discovery
                assert reply == f"PICO_RECEIVER_V1|{pose_port}".encode()
                break
            else:
                pytest.fail("No UDP discovery response")
        finally:
            close()
