import http.client
import json
import threading
import unittest
from unittest.mock import patch

from windows_client.bridge import BrowserBridge, DEVICE_LEASE, FRESH_SECONDS, Receiver


class Frame:
    def as_dict(self):
        return {"tracking": {"head": True, "left": False, "right": True}, "inputs": {}, "poses": {}}


class WorkstationInputStatusTests(unittest.TestCase):
    def setUp(self):
        self.receiver = Receiver()
        self.bridge = BrowserBridge(self.receiver, "https://fixture.example", 0)
        self.thread = threading.Thread(target=self.bridge.serve_forever, kwargs={"poll_interval": 0.01})
        self.thread.start()
        self.addCleanup(self.stop)

    def stop(self):
        self.bridge.stop()
        self.thread.join(2)

    def request(self, method="GET", path="/workstation/input-status", headers=None):
        conn = http.client.HTTPConnection("127.0.0.1", self.bridge.server_port, timeout=2)
        try:
            conn.request(method, path, headers=headers or {})
            r = conn.getresponse()
            return r.status, json.loads(r.read())
        finally:
            conn.close()

    def test_status_is_a_projection_of_receiver_without_consuming_pair_or_stream(self):
        occupied = object()
        self.bridge.active_stream = occupied
        self.bridge.grant = "existing-grant"
        self.assertFalse(self.request()[1]["vr"]["is_locked"])
        self.receiver.peer, self.receiver.frame = "192.0.2.7", Frame()
        self.receiver.received = 10
        for age, locked, fresh in [(0.1, True, True), (FRESH_SECONDS+0.1, True, False),
                                   (DEVICE_LEASE+0.1, False, False)]:
            with self.subTest(age=age), patch("windows_client.bridge.time.perf_counter", return_value=10 + age):
                status, data = self.request()
                self.assertEqual(status, 200)
                self.assertEqual(data["scope"], "workstation_input")
                vr = data["vr"]
                self.assertEqual(set(vr), {"active_peer", "is_locked", "fresh", "age_ms", "tracking"})
                self.assertEqual(vr["active_peer"], "192.0.2.7" if locked else None)
                self.assertEqual((vr["is_locked"], vr["fresh"]), (locked, fresh))
                self.assertEqual(vr["tracking"], {"head": fresh, "left": False, "right": fresh})
                self.assertAlmostEqual(vr["age_ms"], 1000 * age, delta=1)
        self.assertIs(self.bridge.active_stream, occupied)
        self.assertEqual(self.bridge.grant, "existing-grant")

    def test_receipt_age_across_a_windows_tick_is_the_elapsed_two_milliseconds(self):
        with patch("windows_client.bridge.decode_pose_packet", return_value=Frame()), \
                patch("windows_client.bridge.time.monotonic", side_effect=[52.0, 52.015625]), \
                patch("windows_client.bridge.time.perf_counter", side_effect=[17.014, 17.016]):
            self.receiver.accept(b"pose", "192.0.2.7")
            self.assertEqual(self.receiver.snapshot()["age_ms"], 2)

    def test_status_denies_browser_requests_and_wrong_authority(self):
        for headers in [{"Host": "evil.example"}, {"Origin": "https://fixture.example"},
                        {"Sec-Fetch-Site": "cross-site"}]:
            self.assertEqual(self.request(headers=headers)[0], 403)
        self.assertEqual(self.request(method="POST")[0], 403)
        self.assertEqual(self.request(path="/workstation/input-status?query")[0], 403)

    def test_closed_or_failed_receiver_cannot_report_an_active_lease(self):
        self.receiver.peer, self.receiver.frame = "192.0.2.7", Frame()
        self.receiver.received = 10
        with patch("windows_client.bridge.time.perf_counter", return_value=10.1):
            self.receiver.error = "socket unavailable"
            self.assertFalse(self.receiver.input_status()["vr"]["is_locked"])
            self.receiver.error = ""
            self.receiver.closed.set()
            self.assertIsNone(self.receiver.input_status()["vr"]["active_peer"])
