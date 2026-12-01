import concurrent.futures
import http.client
import json
import threading
import time

import pytest

from windows_client.bridge import BrowserBridge, Receiver
from windows_client.lan import HeadsetRequest, VideoEndpoint
from windows_client.platform_video import CAMERAS, PlatformVideo


def call(host, port, method, path, body=None, headers=None, source=None):
    conn = http.client.HTTPConnection(host, port, timeout=3, source_address=(source, 0) if source else None)
    try:
        conn.request(method, path, json.dumps(body) if body is not None else None, headers or {})
        response = conn.getresponse()
        return response.status, json.loads(response.read())
    finally:
        conn.close()


def test_pico_offers_and_receiver_reports_are_scoped_to_paired_session():
    video = PlatformVideo("127.0.0.2", "127.0.0.1")
    receiver = Receiver(platform_video=video)
    assert receiver.snapshot()["pico_video"]
    assert receiver.lan is None
    server = VideoEndpoint(("127.0.0.1", 0), HeadsetRequest)
    server.relay, video.receiver = video, receiver
    site = "https://example.test"
    bridge = BrowserBridge(receiver, site, port=0)
    for srv in (server, bridge):
        threading.Thread(target=srv.serve_forever, kwargs={"poll_interval": .02}, daemon=True).start()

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
        server.shutdown()
        server.server_close()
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
