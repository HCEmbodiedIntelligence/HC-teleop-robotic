from unittest.mock import Mock
import time

from middleware.core.protocol import PACKET_FORMAT, RELEASE_REQUEST
from windows_client.bridge import Receiver
from windows_client.lan import LanRelay
import struct


def packet(seq):
    hand = (0, 0, 0, 0.75, 0, 0, 0, 0, 0)
    return struct.pack(PACKET_FORMAT, b"PICO", 2, seq, seq / 60, 7,
                       *((0, 0, 0, 0, 0, 0, 1) * 3), *hand, *hand)


def test_forward_exact_admitted_native_packets():
    relay = Mock(headset="192.0.2.3")
    receiver = Receiver(lan=relay)
    frame = packet(15)
    receiver.accept(frame, "192.0.2.4")
    receiver.accept(b"invalid", relay.headset)
    relay.forward.assert_not_called()
    receiver.accept(frame, relay.headset)
    receiver.accept(frame, relay.headset)
    receiver.accept(packet(14), relay.headset)
    relay.forward.assert_called_once_with(frame)
    assert receiver.input_status()["vr"]["active_peer"] == relay.headset
    receiver.close()
    relay.release.assert_called_once()


def test_relay_preserves_remote_ownership_and_releases_it_once():
    relay = object.__new__(LanRelay)
    relay.local_ip, relay.headset = "192.0.2.2", "192.0.2.3"
    relay.receiver = Receiver()
    relay.receiver.accept(packet(1), relay.headset)
    relay.gateway_at = time.monotonic()
    relay.gateway = dict(active_peer="192.0.2.9", is_locked=True)
    assert relay.headset_status()["vr"]["active_peer"] == "192.0.2.9"
    relay.gateway["active_peer"] = relay.local_ip
    assert relay.headset_status()["vr"]["active_peer"] == relay.headset
    relay.udp = Mock()
    relay.has_lease = True
    relay.release()
    relay.release()
    relay.udp.send.assert_called_once_with(RELEASE_REQUEST)
