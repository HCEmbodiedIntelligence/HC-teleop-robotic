"""LAN discovery and scoped Fast DDS settings."""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any
import ipaddress
import os
import socket
import subprocess
import sys
import tempfile
import time
from .profiles import (
    ROBOT_WAIST_PROFILES,
    ensure_robot_profile,
    resolve_profile_id_from_status,
)
from .client import MiddlewareHttpClient


def detect_route_interface(peer_ip: str) -> tuple[str | None, str, bool]:
    """探测通往目标机器人 IP 的本机出口 IP、网卡名及是否为有线网卡。"""
    clean_ip = str(peer_ip or "").strip()
    if not clean_ip:
        return None, "", False
    if clean_ip == "localhost" or clean_ip.startswith("127."):
        return "127.0.0.1", "lo", True

    local_ip: str | None = None
    iface = ""
    if sys.platform.startswith("linux"):
        try:
            out = subprocess.check_output(
                ["ip", "-4", "route", "get", clean_ip],
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=0.5,
            )
            tokens = out.split()
            if "dev" in tokens:
                idx = tokens.index("dev")
                if idx + 1 < len(tokens):
                    iface = tokens[idx + 1]
            if "src" in tokens:
                idx = tokens.index("src")
                if idx + 1 < len(tokens):
                    local_ip = tokens[idx + 1]
        except Exception:
            pass

    if not local_ip:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.connect((clean_ip, 7876))
                cand = sock.getsockname()[0]
                if cand and not cand.startswith("127."):
                    local_ip = cand
        except OSError:
            pass

    if local_ip and not iface:
        try:
            import psutil

            for if_name, addrs in psutil.net_if_addrs().items():
                for addr in addrs:
                    if addr.family == socket.AF_INET and addr.address == local_ip:
                        iface = str(if_name)
                        break
                if iface:
                    break
        except Exception:
            pass

    if iface:
        sys_net = Path("/sys/class/net") / iface
        if sys.platform.startswith("linux") and sys_net.exists():
            is_wireless = (
                (sys_net / "wireless").exists()
                or (sys_net / "phy80211").exists()
                or iface.lower().startswith(("wl", "wlan", "wifi"))
            )
        else:
            low_if = iface.lower()
            is_wireless = low_if.startswith("wl") or any(
                tok in low_if for tok in ("wi-fi", "wifi", "wlan", "wireless", "无线", "airport")
            )
        is_wired = not is_wireless
    else:
        is_wired = False
    return local_ip, iface, is_wired


def detect_local_ip_for_peer(peer_ip: str) -> str | None:
    """探测本机通往机器人 IP 所使用的网卡地址，避免多网卡下 FastDDS 走错接口。"""
    local_ip, _iface, _wired = detect_route_interface(peer_ip)
    if local_ip and not local_ip.startswith("127."):
        return local_ip
    return None


def build_fastdds_unicast_xml(local_ip: str, peer_ips: list[str]) -> str:
    """生成限定本机有线网卡 + 组播/单播双发现的 FastDDS 配置（覆盖目标主机全部 Participant ID）。"""
    unique_peers = list(
        dict.fromkeys([ip for ip in ["239.255.0.1", *peer_ips, local_ip] if ip])
    )
    peers_xml = "\n".join(
        f"          <locator><udpv4><address>{ip}</address></udpv4></locator>"
        for ip in unique_peers
    )
    return f"""<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors>
    <transport_descriptor>
      <transport_id>waist_jog_udp_transport</transport_id>
      <type>UDPv4</type>
      <interfaceWhiteList>
        <address>{local_ip}</address>
      </interfaceWhiteList>
    </transport_descriptor>
  </transport_descriptors>
  <participant profile_name="waist_jog_participant" is_default_profile="true">
    <rtps>
      <userTransports>
        <transport_id>waist_jog_udp_transport</transport_id>
      </userTransports>
      <useBuiltinTransports>false</useBuiltinTransports>
      <builtin>
        <initialPeersList>
{peers_xml}
        </initialPeersList>
      </builtin>
    </rtps>
  </participant>
</profiles>
"""


def configure_fastdds_environment(robot_ip: str, domain_id: int) -> str | None:
    """在导入 rclpy 之前设置 ROS_DOMAIN_ID 与 FastDDS 单播发现文件。"""
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    existing = os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", "")
    if existing and not Path(existing).name.startswith("hc_waist_jog_fastdds_"):
        return existing
    if not robot_ip or robot_ip.startswith("127.") or robot_ip == "localhost":
        if existing and Path(existing).name.startswith("hc_waist_jog_fastdds_"):
            Path(existing).unlink(missing_ok=True)
            os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)
        return None

    local_ip = detect_local_ip_for_peer(robot_ip)
    if not local_ip or local_ip == robot_ip:
        return None

    xml_content = build_fastdds_unicast_xml(local_ip, [robot_ip])
    xml_path = Path(tempfile.gettempdir()) / f"hc_waist_jog_fastdds_{os.getpid()}.xml"
    xml_path.write_text(xml_content, encoding="utf-8")
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(xml_path)
    return str(xml_path)


PICO_DISCOVERY_PROBE = b"PICO_DISCOVER_V1"
PANEL_DISCOVERY_PROBE = b"HC_PANEL_DISCOVER_V1"
DEFAULT_DISCOVERY_PORT = 5006


def parse_pico_discovery_reply(raw: bytes | str) -> dict[str, Any] | None:
    """解析头显同款 UDP 5006 广播发现回包 (PICO_RECEIVER_V1|port 或 PICO_RECEIVER_BUSY|port|owner_ip)。"""
    text = raw.decode("utf-8", errors="replace").strip() if isinstance(raw, (bytes, bytearray)) else str(raw).strip()
    if text.startswith("PICO_RECEIVER_V1|"):
        parts = text.split("|")
        port = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 5005
        return {"pose_port": port, "vr_busy": False, "vr_peer_ip": ""}
    if text.startswith("PICO_RECEIVER_BUSY|"):
        parts = text.split("|")
        port = int(parts[1]) if len(parts) > 1 and parts[1].isdigit() else 5005
        owner = parts[2].strip() if len(parts) > 2 else ""
        return {"pose_port": port, "vr_busy": True, "vr_peer_ip": owner}
    return None


@dataclass
class DiscoveredRobot:
    """局域网发现的单台在线机器人摘要（支持同机多网卡自动聚合与有线优先排序）。"""

    robot_ip: str
    http_port: int = 7876
    scheme: str = "http"
    profile_id: str = "x1l"
    raw_profile_id: str = "x1l"
    display_name: str = "X1L"
    domain_id: int = 0
    is_wired: bool = True
    local_iface: str = ""
    hardware_ready: bool | None = None
    safety_stop_active: bool | None = None
    ownership_state: str = "OFF"
    control_source: str = "vr"
    vr_busy: bool = False
    vr_peer_ip: str = ""
    instance_id: str = ""
    alternate_ips: list[str] = field(default_factory=list)
    latency_ms: float = 0.0
    jog_ws_control: bool = False

    @property
    def nic_badge(self) -> str:
        if self.robot_ip == "localhost" or self.robot_ip.startswith("127."):
            return "本机回环"
        if self.is_wired:
            return f"有线({self.local_iface})" if self.local_iface else "有线网卡"
        return f"Wi-Fi({self.local_iface})" if self.local_iface else "无线/其他"

    @property
    def hw_badge(self) -> str:
        if self.hardware_ready is True:
            return "可控制"
        if self.hardware_ready is False:
            if self.safety_stop_active is True:
                return "安全锁定(待解除)"
            return "驱动未就绪"
        return "状态未知"

    @property
    def control_badge(self) -> str:
        state_map = {
            "AUTO": "面板控制中(AUTO)",
            "HOLD": "已暂停(HOLD)",
            "ESTOP": "急停锁定",
            "FAULT": "故障保护",
            "RETURNING": "切换控制中",
            "TAKEOVER": "VR手动接管",
            "MANUAL": "VR手动接管",
        }
        if self.ownership_state and self.ownership_state != "OFF":
            return state_map.get(self.ownership_state, f"控制状态({self.ownership_state})")
        src_map = {"vr": "待机(VR模式)", "motion": "程序模式", "exoskeleton": "外骨骼"}
        base = src_map.get(self.control_source, self.control_source or "待机(VR模式)")
        if self.vr_peer_ip:
            return f"{base}·头显({self.vr_peer_ip})"
        return base

    def summary_label(self) -> str:
        alt = f" (备:{','.join(self.alternate_ips)})" if self.alternate_ips else ""
        icon = "🟢" if self.hardware_ready is True else ("🟡" if self.hardware_ready is False else "⚪")
        return (
            f"{icon} {self.display_name} [{self.robot_ip}{alt}]  —  "
            f"{self.nic_badge} · Domain {self.domain_id} · {self.hw_badge} · {self.control_badge}"
        )


def deduplicate_discovered_robots(candidates: list[DiscoveredRobot]) -> list[DiscoveredRobot]:
    """将同一台机器人的有线与 Wi-Fi 多网卡响应合并为单条，严格优先选用有线网卡 IP（保证 FastDDS 连通）。"""

    def _iface_rank(item: DiscoveredRobot) -> tuple[int, int, float, str]:
        is_loopback = item.robot_ip == "localhost" or item.robot_ip.startswith("127.")
        return (
            0 if (item.is_wired and not is_loopback) else (1 if is_loopback else 2),
            0 if item.hardware_ready is True else 1,
            float(item.latency_ms),
            item.robot_ip,
        )

    by_instance: dict[str, list[DiscoveredRobot]] = {}
    standalone: list[DiscoveredRobot] = []
    seen_ip: set[str] = set()
    for item in sorted(candidates, key=_iface_rank):
        if item.robot_ip in seen_ip:
            continue
        seen_ip.add(item.robot_ip)
        if item.instance_id:
            by_instance.setdefault(item.instance_id, []).append(item)
        else:
            standalone.append(item)

    merged: list[DiscoveredRobot] = list(standalone)
    for group in by_instance.values():
        group_sorted = sorted(group, key=_iface_rank)
        primary = group_sorted[0]
        alts = [g.robot_ip for g in group_sorted[1:] if g.robot_ip != primary.robot_ip]
        primary.alternate_ips = list(dict.fromkeys([*primary.alternate_ips, *alts]))
        merged.append(primary)

    merged.sort(
        key=lambda r: (
            0 if r.hardware_ready is True else (1 if r.hardware_ready is False else 2),
            0 if r.is_wired else 1,
            r.display_name.lower(),
            r.robot_ip,
        )
    )
    return merged


def enumerate_broadcast_targets() -> list[str]:
    """枚举本机所有活跃 IPv4 网段的广播地址，用于像 VR 头显一样跨子网发现全部在线机器人。"""
    targets: set[str] = {"255.255.255.255", "127.0.0.1"}
    if sys.platform.startswith("linux"):
        try:
            out = subprocess.check_output(
                ["ip", "-4", "-o", "addr", "show"],
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=0.5,
            )
            for line in out.splitlines():
                parts = line.split()
                if "brd" in parts:
                    idx = parts.index("brd")
                    if idx + 1 < len(parts):
                        targets.add(parts[idx + 1])
        except Exception:
            pass
    try:
        import psutil

        for addrs in psutil.net_if_addrs().values():
            for addr in addrs:
                if addr.family != socket.AF_INET:
                    continue
                ip_str = str(addr.address or "")
                mask_str = str(addr.netmask or "")
                if not ip_str or ip_str.startswith(("127.", "169.254.")):
                    continue
                if addr.broadcast:
                    targets.add(str(addr.broadcast))
                if mask_str:
                    try:
                        iface = ipaddress.IPv4Interface(f"{ip_str}/{mask_str}")
                        targets.add(str(iface.network.broadcast_address))
                    except ValueError:
                        pass
    except Exception:
        pass
    return sorted(targets)


def probe_robot_endpoint(
    ip: str,
    http_port: int = 7876,
    udp_hint: dict[str, Any] | None = None,
    timeout: float = 0.75,
) -> DiscoveredRobot | None:
    """探测单个机器人 IP 的中间件 /api/status 元信息（机型、Domain ID、硬件就绪度、控制源与网卡属性）。"""
    clean_ip = str(ip or "").strip()
    if not clean_ip:
        return None
    if udp_hint is None:
        try:
            with socket.create_connection((clean_ip, int(http_port)), timeout=min(0.28, timeout)):
                pass
        except OSError:
            return None
    client = MiddlewareHttpClient(clean_ip, http_port)
    t0 = time.monotonic()
    try:
        status = client._request("GET", "/api/status", timeout=timeout)
    except Exception:
        return None
    latency_ms = round((time.monotonic() - t0) * 1000.0, 1)
    if not isinstance(status, dict) or status.get("status") != "ok":
        return None

    rp = status.get("runtime_profile") if isinstance(status.get("runtime_profile"), dict) else {}
    ros_info = status.get("ros") if isinstance(status.get("ros"), dict) else {}
    mux = ros_info.get("command_mux") if isinstance(ros_info.get("command_mux"), dict) else {}
    own = ros_info.get("ownership") if isinstance(ros_info.get("ownership"), dict) else {}
    vr_info = status.get("vr") if isinstance(status.get("vr"), dict) else {}

    profile_id = resolve_profile_id_from_status(status)
    if not profile_id:
        return None
    raw_pid = str(rp.get("profile_id") or rp.get("robot_name") or profile_id)
    disp = str(
        rp.get("profile_display_name")
        or ROBOT_WAIST_PROFILES.get(profile_id, ROBOT_WAIST_PROFILES["x1l"]).display_name
    )
    ensure_robot_profile(profile_id, disp)

    raw_dom = ros_info.get("domain_id")
    if not isinstance(raw_dom, int):
        rp_dom = str(ros_info.get("domain_id") if raw_dom is not None else rp.get("ros_domain_id", "")).strip()
        raw_dom = (
            int(rp_dom)
            if rp_dom.lstrip("-").isdigit()
            else ROBOT_WAIST_PROFILES[profile_id].default_domain_id
        )

    _local_ip, iface, is_wired = detect_route_interface(clean_ip)
    vr_peer = str(
        vr_info.get("active_peer")
        or (udp_hint or {}).get("vr_peer_ip")
        or ""
    ).strip()
    vr_busy = bool(vr_info.get("is_locked") or (udp_hint or {}).get("vr_busy") or vr_peer)
    inst_id = str(own.get("controller_instance_id") or "").strip()
    hw_ready = mux.get("hardware_ready") if isinstance(mux.get("hardware_ready"), bool) else None
    raw_safety = status.get("safety_stop_active")
    safety_stop_active = raw_safety if isinstance(raw_safety, bool) else None

    return DiscoveredRobot(
        robot_ip=clean_ip,
        http_port=http_port,
        scheme=client.scheme,
        profile_id=profile_id,
        raw_profile_id=raw_pid,
        display_name=disp,
        domain_id=int(raw_dom),
        is_wired=is_wired,
        local_iface=iface,
        hardware_ready=hw_ready,
        safety_stop_active=safety_stop_active,
        ownership_state=str(own.get("state") or "OFF").upper(),
        control_source=str(mux.get("source") or "vr").lower(),
        vr_busy=vr_busy,
        vr_peer_ip=vr_peer,
        instance_id=inst_id,
        latency_ms=latency_ms,
        jog_ws_control=bool(status.get("jog_ws_control", False)),
    )


def discover_robots(
    http_port: int = 7876,
    discovery_port: int = DEFAULT_DISCOVERY_PORT,
    timeout_s: float = 0.28,
    extra_ips: list[str] | None = None,
) -> list[DiscoveredRobot]:
    """像 VR 头显一样通过 UDP 5006 广播发现局域网内全部在线机器人，并并发拉取 /api/status 元信息。"""
    udp_found: dict[str, dict[str, Any]] = {}
    bcasts = enumerate_broadcast_targets()
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            sock.settimeout(0.05)
            for burst in range(2):
                for target in bcasts:
                    try:
                        # 兼容新旧全部中间件版本（含 X1 与 X1L）的头显发现报文
                        sock.sendto(PICO_DISCOVERY_PROBE, (target, int(discovery_port)))
                    except OSError:
                        continue
                deadline = time.monotonic() + (timeout_s * 0.5)
                while time.monotonic() < deadline:
                    try:
                        packet, sender = sock.recvfrom(512)
                    except socket.timeout:
                        break
                    except OSError:
                        break
                    parsed = parse_pico_discovery_reply(packet)
                    if parsed is not None:
                        udp_found[sender[0]] = parsed
    except OSError:
        pass

    candidate_ips: list[str] = list(udp_found.keys())
    for prof in ROBOT_WAIST_PROFILES.values():
        if prof.default_ip and prof.default_ip not in candidate_ips:
            candidate_ips.append(prof.default_ip)
    for ip in ("127.0.0.1", *(extra_ips or ())):
        clean = str(ip or "").strip()
        if clean and clean not in candidate_ips:
            candidate_ips.append(clean)

    discovered: list[DiscoveredRobot] = []
    if not candidate_ips:
        return discovered

    with ThreadPoolExecutor(max_workers=min(8, len(candidate_ips))) as pool:
        futures = [
            pool.submit(probe_robot_endpoint, ip, http_port, udp_found.get(ip), 1.0)
            for ip in candidate_ips
        ]
        for fut in futures:
            try:
                item = fut.result()
                if item is not None:
                    discovered.append(item)
            except Exception:
                continue

    return deduplicate_discovered_robots(discovered)
