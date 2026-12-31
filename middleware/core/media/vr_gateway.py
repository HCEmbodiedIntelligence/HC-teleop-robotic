# 启用未来的类型注解特性（PEP 563），允许在类型定义尚未完成或类自身方法内部使用类名作为注解
from __future__ import annotations

import os
import queue
import selectors
import socket
import threading
import time
from typing import Any, Callable

from ..hand_protocol import HandFrameAssembler, decode_hand_packet
from ..network import enable_packet_info, receive_packet, reply_packet
from ..protocol import (
    DISCOVERY_REQUEST,
    RELEASE_REQUEST,
    PacketError,
    decode_pose_packet,
    encode_json_packet,
    envelope,
    is_sequence_newer,
    packet_loss_count,
)

_MAX_PEER_PACKET_INFO = 64
PANEL_DISCOVERY_REQUEST = b"HC_PANEL_DISCOVER_V1"


class VrGateway:
    """VR 头显网关服务类：负责 UDP 多端口监听、排他会话租约、看门狗监控与双线程异步解耦。"""

    def __init__(
        self,
        config: dict[str, Any],
        on_pose: Callable[[Any, dict[str, Any]], None],
        on_event: Callable[[dict[str, Any], list[str]], None],
        on_timeout: Callable[[str], None],
        on_hand: Callable[[dict[str, Any]], None] | None = None,
    ):
        self.config = config
        self.on_pose = on_pose
        self.on_event = on_event
        self.on_timeout = on_timeout
        self.on_hand = on_hand
        self.on_native_owner = None
        self.on_owner_release = None
        self._lease_lock = threading.RLock()
        self._last_owner_sample = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._processor_thread: threading.Thread | None = None
        self._pose_queue: queue.Queue[tuple[Any, dict[str, Any], dict[str, Any] | None]] = queue.Queue(
            maxsize=max(2, int(config.get("processing_queue_size", 8)))
        )
        self.exclusive_mode: bool = bool(config.get("exclusive_mode", True))
        self.lease_timeout_s: float = float(config.get("lease_timeout_s", 3.0))
        self._active_peer: tuple[str, int] | None = None
        self._last_known_peer_ip: str | None = None
        self._lease_expires_at: float = 0.0
        self._outbound: socket.socket | None = None
        self._peer_packet_info: dict[str, bytes] = {}
        self._lock = threading.Lock()
        self._status: dict[str, Any] = {
            "state": "disabled" if not config.get("enabled", True) else "starting",
            "peer": None,
            "active_peer": None,
            "last_packet_at": None,
            "tracking": {"head": False, "left": False, "right": False},
            "inputs": {
                "left": {"held": [], "trigger": 0.0, "grip": 0.0},
                "right": {"held": [], "trigger": 0.0, "grip": 0.0},
            },
            "protocol_version": None,
            "hand_port": None,
            "input_mode": None,
            "hand_received": 0,
            "arm_follow_enabled": False,
            "palms_together_holding": False,
            "home_triggered_count": 0,
            "controller_events": 0,
            "received": 0,
            "lost": 0,
            "old": 0,
            "invalid": 0,
            "unauthorized_dropped": 0,
            "processing_dropped": 0,
            "processed": 0,
            "sent": 0,
            "send_errors": 0,
            "timeout": False,
            "sample_stale": False,
            "error": None,
        }

    def start(self) -> None:
        if not self.config.get("enabled", True):
            return
        self._processor_thread = threading.Thread(
            target=self._process_poses, name="vr-pose-processor", daemon=True
        )
        self._processor_thread.start()
        self._thread = threading.Thread(target=self._run, name="vr-gateway", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3)
        if self._processor_thread is not None:
            self._processor_thread.join(timeout=3)
        if self._outbound is not None:
            self._outbound.close()
            self._outbound = None

    def status(self) -> dict[str, Any]:
        """获取当前 VR 网关的实时运行状态快照（加锁并执行拷贝，保证线程安全）。"""
        with self._lock:
            result = dict(self._status)
            result["tracking"] = dict(self._status["tracking"])
            result["inputs"] = {
                side: dict(value) for side, value in self._status["inputs"].items()
            }
            active_peer = self._active_peer
            lease_expires_at = self._lease_expires_at
            result["active_peer"] = active_peer[0] if active_peer else None
            result["is_locked"] = (
                self.exclusive_mode
                and active_peer is not None
                and time.monotonic() < lease_expires_at
            )
            return result

    def while_platform_slot_free(self, operation):
        """Exclude simultaneous direct-headset admission. Never acquire a lease here."""
        with self._lease_lock:
            if (
                not self.exclusive_mode
                or self._stop.is_set()
                or (self._active_peer is not None and self._active_peer[0] != "127.0.0.2")
            ):
                return False, "local headset owns control"
            return operation()

    def _release_owner(self, sender: tuple[str, int]) -> bool:
        """Called only for a RELEASE decoded on either native UDP socket."""
        with self._lease_lock:
            if self._active_peer is None or self._active_peer[0] != sender[0]:
                return False
            now = time.monotonic()
            sample = self._last_owner_sample
            explicit = bool(
                self.exclusive_mode
                and sender[0] != "127.0.0.2"
                and now < self._lease_expires_at
                and sample
                and sample[0] == sender[0]
                and now - sample[1] <= float(self.config["pose_timeout_ms"]) / 1000
            )
            self._last_owner_sample = None
            self._active_peer = None
            self._lease_expires_at = 0.0
        self._set_status(peer=None, active_peer=None)
        return bool(explicit and self.on_owner_release and self.on_owner_release())

    def send_event(self, event: dict[str, Any]) -> bool:
        """通过 UDP 向目标 VR 头显下发控制事件。"""
        host = self.config.get("outbound_host") or ""
        if not host:
            active_peer = self._active_peer
            if self.exclusive_mode and active_peer is not None:
                host = active_peer[0]
            else:
                current = self.status().get("peer")
                host = current[0] if current else ""
        if not host:
            with self._lock:
                host = self._last_known_peer_ip or ""
        if not host:
            return False
        try:
            payload = encode_json_packet(event)
            if len(payload) > 65507:
                raise ValueError("JSON event exceeds UDP datagram limit")
            if self._outbound is None:
                self._outbound = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            with self._lock:
                packet_info = self._peer_packet_info.get(host)
            reply_packet(
                self._outbound,
                payload,
                (host, int(self.config["outbound_port"])),
                packet_info,
            )
            self._increment("sent")
            return True
        except (OSError, ValueError) as exc:
            with self._lock:
                self._status["send_errors"] += 1
                self._status["error"] = f"send failed: {exc}"
            return False

    def _authorize_peer(
        self, sender: tuple[str, int], now: float, *, acquire_new: bool = True
    ) -> bool:
        """执行排他独占会话的鉴权与续约逻辑；锁内严禁打印或嵌套获取 _lock。"""
        acquired_log: str | None = None
        new_active_peer: str | None = None
        unauthorized = False

        with self._lease_lock:
            if not self.exclusive_mode:
                return True
            if self._active_peer is None or now >= self._lease_expires_at:
                if not acquire_new:
                    return False
                self._last_owner_sample = None
                if self._active_peer is None or self._active_peer[0] != sender[0]:
                    acquired_log = (
                        f"[VrGateway] Exclusive session acquired by {sender[0]}:{sender[1]}"
                    )
                self._active_peer = sender
                self._lease_expires_at = now + self.lease_timeout_s
                new_active_peer = sender[0]
            elif sender[0] != self._active_peer[0]:
                unauthorized = True
            else:
                self._lease_expires_at = now + self.lease_timeout_s
                return True

        if unauthorized:
            self._increment("unauthorized_dropped")
            return False
        if acquired_log is not None:
            print(acquired_log, flush=True)
        if sender[0] != "127.0.0.2":
            with self._lock:
                self._last_known_peer_ip = sender[0]
        if new_active_peer is not None:
            self._set_status(active_peer=new_active_peer)
        return True

    def _is_peer_blocked_fast(self, sender_ip: str, now: float) -> bool:
        if not self.exclusive_mode:
            return False
        with self._lease_lock:
            active_peer = self._active_peer
            return bool(
                active_peer is not None
                and now < self._lease_expires_at
                and sender_ip != active_peer[0]
            )

    def _open_udp_socket(self, port: int, *, rcvbuf: int | None = None) -> tuple[socket.socket, Any]:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if rcvbuf is not None:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, rcvbuf)
        sock.bind((self.config["listen_host"], int(port)))
        sock.setblocking(False)
        return sock, enable_packet_info(sock)

    def _cache_peer_packet_info(
        self, peer_ip: str, packet_info: Any, local_cache: dict[str, Any]
    ) -> None:
        if packet_info is None or local_cache.get(peer_ip) == packet_info:
            return
        local_cache.pop(peer_ip, None)
        local_cache[peer_ip] = packet_info
        if len(local_cache) > _MAX_PEER_PACKET_INFO:
            local_cache.pop(next(iter(local_cache)))
        with self._lock:
            self._peer_packet_info.pop(peer_ip, None)
            self._peer_packet_info[peer_ip] = packet_info
            if len(self._peer_packet_info) > _MAX_PEER_PACKET_INFO:
                self._peer_packet_info.pop(next(iter(self._peer_packet_info)))

    def _handle_discovery_packet(
        self,
        discovery_socket: socket.socket,
        packet: bytes,
        sender: tuple[str, int],
        packet_info: Any,
        pose_port: int,
        discovery_response: bytes,
        hand_assembler: HandFrameAssembler,
    ) -> bool:
        cmd = packet.strip()
        if cmd in (DISCOVERY_REQUEST, PANEL_DISCOVERY_REQUEST):
            now = time.monotonic()
            with self._lease_lock:
                active_peer = self._active_peer
                is_busy = (
                    self.exclusive_mode
                    and active_peer is not None
                    and now < self._lease_expires_at
                    and sender[0] != active_peer[0]
                )
                owner_ip = active_peer[0] if active_peer is not None else ""
            if is_busy:
                busy_resp = f"PICO_RECEIVER_BUSY|{pose_port}|{owner_ip}".encode("ascii")
                reply_packet(discovery_socket, busy_resp, sender, packet_info)
            else:
                if cmd == DISCOVERY_REQUEST and sender[0] != "127.0.0.2":
                    with self._lock:
                        if self._last_known_peer_ip is None:
                            self._last_known_peer_ip = sender[0]
                reply_packet(discovery_socket, discovery_response, sender, packet_info)
            return False
        if cmd == RELEASE_REQUEST:
            if self._release_owner(sender):
                hand_assembler.reset(clear_session=True)
                return True
        return False

    @staticmethod
    def _hand_control_dict(
        *,
        arm_follow_enabled: bool = False,
        both_dorsal_up: bool = False,
        both_fist_armed: bool = False,
        robot_home_triggered: bool = False,
        palms_together_holding: bool = False,
    ) -> dict[str, bool]:
        return {
            "arm_follow_enabled": arm_follow_enabled,
            "both_dorsal_up": both_dorsal_up,
            "both_fist_armed": both_fist_armed,
            "robot_home_triggered": robot_home_triggered,
            "palms_together_holding": palms_together_holding,
        }

    def _handle_hand_datagram(
        self,
        packet: bytes,
        sender: tuple[str, int],
        now: float,
        max_hand_age_s: float,
        hand_assembler: HandFrameAssembler,
        state: dict[str, Any],
    ) -> tuple[Any, dict[str, Any], dict[str, Any] | None, int] | None:
        if self._is_peer_blocked_fast(sender[0], now):
            self._increment("unauthorized_dropped")
            return None
        try:
            hand_pkt = decode_hand_packet(packet)
        except PacketError:
            self._increment("invalid")
            return None
        if not self._authorize_peer(sender, now, acquire_new=not hand_pkt.stop_packet):
            return None

        last_hand_sender = state["last_hand_sender"]
        if last_hand_sender is not None and sender[0] != last_hand_sender[0]:
            hand_assembler.on_sender_changed()
        state["last_hand_sender"] = sender

        accepted, lost, pose, is_stop = hand_assembler.ingest(
            hand_pkt, now, max_hand_age_s=max_hand_age_s
        )
        if not accepted:
            self._increment("old")
            return None

        with self._lock:
            self._status["hand_received"] += 1
            self._status["lost"] += lost

        if is_stop:
            if pose is not None:
                pose_dict = pose.as_dict()
                pose_dict["hc_received_ns"] = time.time_ns()
                pose_dict["input_mode"] = "hand"
                pose_dict["hand_control"] = self._hand_control_dict()
                with self._lock:
                    self._status.update(
                        peer=[sender[0], sender[1]],
                        last_packet_at=time.time(),
                        tracking=pose_dict["tracking"],
                        inputs=pose_dict["inputs"],
                        protocol_version=pose.protocol_version,
                        input_mode="hand",
                        arm_follow_enabled=False,
                        palms_together_holding=False,
                        received=self._status["received"] + 1,
                    )
                self._enqueue_pose(pose, pose_dict, None)
            if self._release_owner(sender) or self.on_owner_release is None:
                state["ever_received"] = False
            state["head_invalid_active"] = False
            state["last_input_mode"] = None
            return None

        if pose is None:
            state["last_packet_time"] = now
            state["ever_received"] = True
            return None

        if state["last_input_mode"] == "controller":
            state["last_vr_timestamp"] = None
        state["last_input_mode"] = "hand"

        received_ns = time.time_ns()
        pose_dict = pose.as_dict()
        pose_dict["hc_received_ns"] = received_ns
        pose_dict["input_mode"] = "hand"
        pose_dict["hand_control"] = self._hand_control_dict(
            arm_follow_enabled=hand_pkt.arm_follow_enabled,
            both_dorsal_up=hand_pkt.both_dorsal_up,
            both_fist_armed=hand_pkt.both_fist_armed,
            robot_home_triggered=hand_pkt.robot_home_triggered,
            palms_together_holding=hand_pkt.palms_together_holding,
        )
        hand_snapshot = (
            hand_assembler.snapshot(now, received_ns, max_hand_age_s=max_hand_age_s)
            if self.on_hand is not None
            else None
        )
        state["arm_follow_enabled"] = hand_pkt.arm_follow_enabled
        state["palms_together_holding"] = hand_pkt.palms_together_holding
        state["home_triggered_count"] = hand_assembler.home_trigger_count
        return pose, pose_dict, hand_snapshot, 0

    def _handle_pose_datagram(
        self,
        packet: bytes,
        sender: tuple[str, int],
        now: float,
        hand_assembler: HandFrameAssembler,
        state: dict[str, Any],
    ) -> tuple[Any, dict[str, Any], dict[str, Any] | None, int] | None:
        if not self._authorize_peer(sender, now, acquire_new=True):
            return None
        try:
            pose = decode_pose_packet(packet)
        except PacketError:
            self._increment("invalid")
            return None

        last_sender = state["last_sender"]
        if last_sender is not None and sender != last_sender:
            state["last_sequence"] = None
            state["last_vr_timestamp"] = None
        state["last_sender"] = sender

        last_sequence = state["last_sequence"]
        if not is_sequence_newer(pose.sequence, last_sequence):
            self._increment("old")
            return None

        lost = packet_loss_count(pose.sequence, last_sequence)
        gap_ms = (now - state["last_packet_time"]) * 1000
        if last_sequence is not None and gap_ms >= 300:
            self._set_status(
                last_pose_gap={
                    "received_at": time.time(),
                    "receive_gap_ms": round(gap_ms, 1),
                    "missing_packets": lost,
                    "previous_sequence": last_sequence,
                    "sequence": pose.sequence,
                    "previous_vr_timestamp": state["last_vr_timestamp"],
                    "vr_timestamp": pose.vr_timestamp,
                }
            )
        state["last_sequence"] = pose.sequence

        if state["last_input_mode"] == "hand":
            hand_assembler.reset(clear_session=True)
            state["last_vr_timestamp"] = None
        state["last_input_mode"] = "controller"

        pose_dict = pose.as_dict()
        pose_dict["hc_received_ns"] = time.time_ns()
        pose_dict["input_mode"] = "controller"
        state["arm_follow_enabled"] = False
        state["palms_together_holding"] = False
        state["home_triggered_count"] = hand_assembler.home_trigger_count
        return pose, pose_dict, None, lost

    def _commit_pose_frame(
        self,
        pose: Any,
        pose_dict: dict[str, Any],
        hand_snapshot: dict[str, Any] | None,
        lost: int,
        sender: tuple[str, int],
        now: float,
        state: dict[str, Any],
    ) -> None:
        state["last_packet_time"] = now
        state["ever_received"] = True
        last_vr_ts = state["last_vr_timestamp"]
        sample_advanced = last_vr_ts is None or abs(pose.vr_timestamp - last_vr_ts) > 1e-9
        if sample_advanced:
            state["last_vr_timestamp"] = pose.vr_timestamp
            state["last_sample_progress_time"] = now

        tracking = pose_dict["tracking"]
        inputs = pose_dict["inputs"]
        with self._lock:
            self._status.update(
                peer=[sender[0], sender[1]],
                last_packet_at=time.time(),
                tracking=tracking,
                inputs=inputs,
                protocol_version=pose.protocol_version,
                input_mode=state["last_input_mode"],
                arm_follow_enabled=state["arm_follow_enabled"],
                palms_together_holding=state["palms_together_holding"],
                home_triggered_count=state["home_triggered_count"],
                received=self._status["received"] + 1,
                lost=self._status["lost"] + lost,
                timeout=False if sample_advanced else self._status["timeout"],
                sample_stale=False if sample_advanced else self._status["sample_stale"],
            )

        if not tracking["head"]:
            self._last_owner_sample = None
        elif sample_advanced:
            if self._last_owner_sample is None and sender[0] != "127.0.0.2" and self.on_native_owner:
                self.on_native_owner()
            self._last_owner_sample = (sender[0], now)

        self._enqueue_pose(pose, pose_dict, hand_snapshot)

        if not tracking["head"] and not state["head_invalid_active"]:
            state["head_invalid_active"] = True
            self.on_timeout("head tracking invalid")
        elif tracking["head"]:
            state["head_invalid_active"] = False

    def _check_lease_and_watchdog(
        self,
        loop_now: float,
        timeout_seconds: float,
        hand_assembler: HandFrameAssembler,
        state: dict[str, Any],
    ) -> None:
        expired_ip: str | None = None
        with self._lease_lock:
            if (
                self.exclusive_mode
                and self._active_peer is not None
                and loop_now >= self._lease_expires_at
            ):
                expired_ip = self._active_peer[0]
                self._active_peer = None
                self._lease_expires_at = 0.0
        if expired_ip is not None:
            print(f"[VrGateway] Exclusive session lease expired for {expired_ip}", flush=True)
            hand_assembler.reset(clear_session=True)
            self._set_status(
                peer=None,
                active_peer=None,
                arm_follow_enabled=False,
                palms_together_holding=False,
            )

        if not state["ever_received"]:
            return
        with self._lock:
            already_timed_out = bool(self._status["timeout"])
        if already_timed_out:
            return

        elapsed = loop_now - state["last_packet_time"]
        sample_elapsed = loop_now - state["last_sample_progress_time"]
        if elapsed > timeout_seconds:
            hand_assembler.reset(clear_session=True)
            self._set_status(
                timeout=True,
                arm_follow_enabled=False,
                palms_together_holding=False,
            )
            self.on_timeout(f"no VR pose data for {elapsed * 1000:.0f} ms")
        elif sample_elapsed > timeout_seconds:
            hand_assembler.reset(clear_session=True)
            self._set_status(
                timeout=True,
                sample_stale=True,
                arm_follow_enabled=False,
                palms_together_holding=False,
            )
            self.on_timeout(f"VR pose sample stale for {sample_elapsed * 1000:.0f} ms")

    @staticmethod
    def _elevate_vr_thread_nice(target_nice: int = -5) -> None:
        """Best-effort Linux per-thread nice elevation for low-jitter 60 Hz VR ingress."""
        if not hasattr(os, "setpriority") or not hasattr(threading, "get_native_id"):
            return
        try:
            tid = threading.get_native_id()
            if os.getpriority(os.PRIO_PROCESS, tid) > target_nice:
                os.setpriority(os.PRIO_PROCESS, tid, target_nice)
        except OSError:
            pass

    def _run(self) -> None:
        """网络主循环线程入口：创建套接字、多路复用收包及派发看门狗检查。"""
        self._elevate_vr_thread_nice(-5)
        pose_socket = discovery_socket = hand_socket = None
        selector = None
        try:
            pose_socket, pose_packet_info = self._open_udp_socket(
                self.config["pose_port"], rcvbuf=1024 * 1024
            )
            discovery_socket, discovery_packet_info = self._open_udp_socket(
                self.config["discovery_port"]
            )
            pose_port = pose_socket.getsockname()[1]
            discovery_port = discovery_socket.getsockname()[1]
            discovery_response = f"PICO_RECEIVER_V1|{pose_port}".encode("ascii")

            configured_hand_port = int(self.config.get("hand_port", 0) or 0)
            actual_hand_port: int | None = None
            hand_packet_info: Any = False
            if configured_hand_port > 0 and configured_hand_port not in (pose_port, discovery_port):
                hand_socket, hand_packet_info = self._open_udp_socket(
                    configured_hand_port, rcvbuf=1024 * 1024
                )
                actual_hand_port = hand_socket.getsockname()[1]

            socket_pkt_info: dict[socket.socket, Any] = {
                pose_socket: pose_packet_info,
                discovery_socket: discovery_packet_info,
            }
            listen_sockets = [pose_socket, discovery_socket]
            if hand_socket is not None:
                listen_sockets.append(hand_socket)
                socket_pkt_info[hand_socket] = hand_packet_info

            selector = selectors.DefaultSelector()
            for sock in listen_sockets:
                selector.register(sock, selectors.EVENT_READ)

            self._set_status(
                state="running",
                error=None,
                pose_port=pose_port,
                hand_port=actual_hand_port,
            )

            now0 = time.monotonic()
            timeout_seconds = float(self.config["pose_timeout_ms"]) / 1000.0
            max_hand_age_s = max(0.25, timeout_seconds)
            hand_assembler = HandFrameAssembler()
            local_peer_packet_info: dict[str, Any] = {}
            state: dict[str, Any] = {
                "last_sequence": None,
                "last_sender": None,
                "last_hand_sender": None,
                "last_input_mode": None,
                "last_packet_time": now0,
                "last_sample_progress_time": now0,
                "last_vr_timestamp": None,
                "ever_received": False,
                "head_invalid_active": False,
                "arm_follow_enabled": False,
                "palms_together_holding": False,
                "home_triggered_count": 0,
            }

            while not self._stop.is_set():
                events = selector.select(min(0.05, timeout_seconds / 2))
                readable = {key.fileobj for key, _ in events}
                # Preserve pose, discovery, hand order when several ports wake up.
                for current_socket in listen_sockets:
                    if current_socket not in readable:
                        continue
                    pkt_info_flag = socket_pkt_info[current_socket]
                    while True:
                        try:
                            packet, sender, packet_info = receive_packet(
                                current_socket, pkt_info_flag
                            )
                        except BlockingIOError:
                            break
                        self._cache_peer_packet_info(
                            sender[0], packet_info, local_peer_packet_info
                        )

                        if current_socket is discovery_socket:
                            if self._handle_discovery_packet(
                                discovery_socket,
                                packet,
                                sender,
                                packet_info,
                                pose_port,
                                discovery_response,
                                hand_assembler,
                            ):
                                state["ever_received"] = False
                            continue

                        if packet.strip() == RELEASE_REQUEST:
                            if self._release_owner(sender):
                                state["ever_received"] = False
                                hand_assembler.reset(clear_session=True)
                            continue

                        now = time.monotonic()
                        if hand_socket is not None and current_socket is hand_socket:
                            result = self._handle_hand_datagram(
                                packet, sender, now, max_hand_age_s, hand_assembler, state
                            )
                        else:
                            result = self._handle_pose_datagram(
                                packet, sender, now, hand_assembler, state
                            )
                        if result is not None:
                            pose, pose_dict, hand_snapshot, lost = result
                            self._commit_pose_frame(
                                pose, pose_dict, hand_snapshot, lost, sender, now, state
                            )

                self._check_lease_and_watchdog(
                    time.monotonic(), timeout_seconds, hand_assembler, state
                )
        except OSError as exc:
            self._set_status(state="error", error=f"{type(exc).__name__}: {exc}")
        finally:
            if selector is not None:
                selector.close()
            for sock in (pose_socket, hand_socket, discovery_socket):
                if sock is not None:
                    sock.close()
            if self.status()["state"] != "error":
                self._set_status(state="stopped")

    def _enqueue_pose(
        self,
        pose: Any,
        pose_dict: dict[str, Any],
        hand_snapshot: dict[str, Any] | None = None,
    ) -> None:
        """非阻塞式位姿入队策略：宁可丢弃旧样本，也绝不阻塞 UDP 接收网络循环。"""
        item = (pose, pose_dict, hand_snapshot)
        try:
            self._pose_queue.put_nowait(item)
            return
        except queue.Full:
            pass
        try:
            self._pose_queue.get_nowait()
            self._increment("processing_dropped")
        except queue.Empty:
            pass
        try:
            self._pose_queue.put_nowait(item)
        except queue.Full:
            self._increment("processing_dropped")

    def _process_poses(self) -> None:
        """位姿消费处理线程：在独立线程中执行下游 ROS 控制发布、Web 广播和手柄事件解析。"""
        self._elevate_vr_thread_nice(-5)
        web_interval = 1.0 / max(1.0, float(self.config.get("web_pose_hz", 30.0)))
        last_web_emit = 0.0
        while not self._stop.is_set():
            try:
                pose, pose_dict, hand_snapshot = self._pose_queue.get(timeout=0.1)
            except queue.Empty:
                continue

            try:
                self.on_pose(pose, pose_dict)
                if hand_snapshot is not None and self.on_hand is not None:
                    self.on_hand(hand_snapshot)
                self._increment("processed")

                now = time.monotonic()
                if now - last_web_emit >= web_interval:
                    self.on_event(
                        envelope("vr_pose", "vr_udp", pose_dict), ["websocket"]
                    )
                    last_web_emit = now

                for side, controller_input in (
                    ("left", pose.left_input),
                    ("right", pose.right_input),
                ):
                    if not (
                        controller_input.pressed_mask
                        or controller_input.released_mask
                    ):
                        continue
                    event_payload = {
                        "side": side,
                        "sequence": pose.sequence,
                        "vr_timestamp": pose.vr_timestamp,
                        "held": controller_input.decode_buttons(
                            controller_input.held_mask
                        ),
                        "pressed": controller_input.decode_buttons(
                            controller_input.pressed_mask
                        ),
                        "released": controller_input.decode_buttons(
                            controller_input.released_mask
                        ),
                        "pressed_mask": controller_input.pressed_mask,
                        "released_mask": controller_input.released_mask,
                    }
                    self._increment("controller_events")
                    self.on_event(
                        envelope("vr_controller_event", "vr_udp", event_payload),
                        ["websocket"],
                    )
            except Exception as exc:
                self._set_status(error=f"pose processing failed: {type(exc).__name__}: {exc}")

    def _set_status(self, **changes: Any) -> None:
        """线程安全地批量更新网关内部状态字典。"""
        with self._lock:
            self._status.update(changes)

    def _increment(self, key: str) -> None:
        """线程安全地对网关内部状态字典中的指定数值计数器自增 1。"""
        with self._lock:
            self._status[key] += 1
