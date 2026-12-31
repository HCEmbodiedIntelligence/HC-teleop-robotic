from __future__ import annotations

import copy
import hashlib
import ipaddress
import math
import os
import re
import subprocess
import tempfile
import threading
from pathlib import Path
from typing import Any, Callable
from urllib.parse import urlsplit

import yaml


DEFAULT_CONFIG: dict[str, Any] = {
    "server": {"host": "127.0.0.1", "port": 7876},
    "robot_profiles": {"root": "../adapters/robots", "active": "x1"},
    "simulation": {"headless": False, "with_control": True, "debug_joints": False, "startup_timeout_sec": 120},
    "ros": {
        "enabled": True,
        "isolated_control_process": True,
        "domain_id": 14,
        "node_name": "hc_teleop_middleware",
        "intervention": {
            "legacy_topics": False,
            "automatic_recording": True,
            "first_point_jump_rad": 0.50,
            "max_target_error_rad": 0.30,
            "max_arm_velocity_rad_s": 0.25,
            "max_arm_acceleration_rad_s2": 3.0,
            "peer_heartbeat_timeout_sec": 1.0,
        },
        "command_mux": {
            "enabled": True,
            "source": "vr",
            "vr_topic": "/control/vr/joint_states",
            "exoskeleton_topic": "/control/exoskeleton/joint_states",
            "output_topic": "/action/joint_states",
            "control_source_topic": "/control/source",
            "hardware_ready_topic": "/status/hardware/ready",
            "hardware_enable_topic": "/control/hardware/enabled",
            "motion_topic": "/control/motion/joint_targets",
            "motion_permit_topic": "/control/motion/permit",
            "hardware_ready_timeout_sec": 0.5,
            "expected_joints": [],
        },
        "subscriptions": [],
        "recording": {
            "directory": "runtime/topic_recordings",
            "format": "mcap",
            "lerobot_fps": 15,
            "lerobot_task": "遥操作",
        },
    },
    "vr": {
        "enabled": True,
        "listen_host": "0.0.0.0",
        "pose_port": 5005,
        "hand_port": 5008,
        "discovery_port": 5006,
        "outbound_host": "",
        "outbound_port": 5007,
        "pose_timeout_ms": 200,
        "publish_to_ros": True,
        "data_topic": "/vrdata",
        "hand_data_topic": "/vrhand",
        # Dashboard pose rendering is diagnostic only.  Keeping it below the
        # camera/control rates prevents UI JSON from competing with WebRTC.
        "web_pose_hz": 10.0,
    },
    "safety": {
        "enabled": True,
        "stop_on_startup": True,
        "stop_topic": "/control/emergency_stop",
    },
    "camera": {
        "enabled": False,
        "source": "ros",
        "topic": "/observation/cameras/head/color/compressed",
        "custom_topic": "",
        "streams": [],
        "width": 640,
        "height": 400,
        "fps": 30,
        "codec": "H264",
        "encoder_backend": "x264",
        "dscp": None,
        "fec": {"enabled": False, "group_size": 5, "media_bitrate_ratio": 0.8},
    },
}


ROBOT_MIDDLEWARE_DEFAULTS: dict[str, Any] = {
    "camera": copy.deepcopy(DEFAULT_CONFIG["camera"]),
    "safety": copy.deepcopy(DEFAULT_CONFIG["safety"]),
    "ros": {
        "subscriptions": [
            {"topic": topic, "type": "sensor_msgs/msg/JointState", "enabled": True,
             "outputs": ["websocket", "record"], "event_max_hz": 20.0}
            for topic in ("/observation/joint_states", "/action/joint_states")
        ],
        "command_mux": copy.deepcopy(DEFAULT_CONFIG["ros"]["command_mux"]),
        "intervention": copy.deepcopy(DEFAULT_CONFIG["ros"]["intervention"]),
    },
    "vr": {"pose_timeout_ms": 600, "web_pose_hz": 10.0},
}


_COOKIE_NAME_RE = re.compile(r"^[A-Za-z0-9_.-]{1,64}$")
_HOST_LABEL_RE = re.compile(r"^[A-Za-z0-9._-]+$")


def _strip_ipv4_mapped(remote: str | None) -> str:
    value = str(remote or "").strip()
    if value.startswith("::ffff:"):
        value = value[7:]
    if "%" in value:
        value = value.split("%", 1)[0]
    return value


def is_loopback_remote(remote: str | None) -> bool:
    """Return True only for true loopback client addresses (127.0.0.0/8, ::1, localhost)."""
    value = _strip_ipv4_mapped(remote)
    if not value:
        return False
    if value.lower() == "localhost":
        return True
    try:
        return ipaddress.ip_address(value).is_loopback
    except ValueError:
        return False


def is_trusted_proxy(
    remote: str | None, trusted_proxies: tuple[str, ...] | list[str]
) -> bool:
    """Return True only when remote IP falls within an explicitly trusted proxy CIDR."""
    if not trusted_proxies:
        return False
    value = _strip_ipv4_mapped(remote)
    if not value:
        return False
    try:
        addr = ipaddress.ip_address(value)
    except ValueError:
        return False
    for entry in trusted_proxies:
        try:
            net = ipaddress.ip_network(str(entry).strip(), strict=False)
        except ValueError:
            continue
        if addr in net:
            return True
    return False


def sanitize_host_header(raw_host: str | None) -> str:
    """Validate and normalize Host / X-Forwarded-Host header values against injection."""
    raw = str(raw_host or "").split(",", 1)[0].strip()
    if not raw or len(raw) > 255:
        return ""
    if any(ch in raw for ch in ("/", "\\", "?", "#", "@", " ", "\t", "\r", "\n", "\x00")):
        return ""
    if raw.startswith("["):
        end_idx = raw.find("]")
        if end_idx <= 1:
            return ""
        ipv6_part = raw[1:end_idx]
        rest = raw[end_idx + 1 :]
        try:
            ipaddress.IPv6Address(ipv6_part)
        except ValueError:
            return ""
        if rest:
            if not rest.startswith(":") or not rest[1:].isdigit():
                return ""
            port = int(rest[1:])
            if not 1 <= port <= 65535:
                return ""
        return raw.lower()
    if ":" in raw:
        host_part, port_part = raw.rsplit(":", 1)
        if not host_part or not port_part.isdigit():
            return ""
        port = int(port_part)
        if not 1 <= port <= 65535:
            return ""
    else:
        host_part = raw
    if not _HOST_LABEL_RE.fullmatch(host_part) or ".." in host_part:
        return ""
    return raw.lower()


def normalize_origin(raw: str | None) -> str:
    """Normalize an HTTP(S) origin string; returns '' for invalid or wildcard origins."""
    value = str(raw or "").strip()
    if not value or value == "*" or value.lower() == "null":
        return ""
    if any(ord(ch) < 32 or ch.isspace() for ch in value):
        return ""
    try:
        parsed = urlsplit(value)
    except ValueError:
        return ""
    scheme = (parsed.scheme or "").lower()
    if scheme not in ("http", "https") or not parsed.netloc:
        return ""
    if parsed.username is not None or parsed.password is not None:
        return ""
    if parsed.path not in ("", "/") or parsed.query or parsed.fragment:
        return ""
    if parsed.path == "/" and value.endswith("/"):
        # Origins do not carry trailing slashes; accept normalized form if valid host.
        pass
    elif parsed.path:
        return ""
    host = sanitize_host_header(parsed.netloc)
    if not host:
        return ""
    return f"{scheme}://{host}"


def _normalize_public_base_url(raw: str | None) -> str:
    value = str(raw or "").strip()
    if not value:
        return ""
    if any(ord(ch) < 32 or ch.isspace() for ch in value):
        raise ConfigError("server.public_base_url must not contain whitespace or control characters")
    try:
        parsed = urlsplit(value)
    except ValueError as exc:
        raise ConfigError(f"server.public_base_url is invalid: {exc}") from exc
    scheme = (parsed.scheme or "").lower()
    if scheme not in ("http", "https") or not parsed.netloc:
        raise ConfigError("server.public_base_url must be an http:// or https:// URL")
    if parsed.username is not None or parsed.password is not None or parsed.query or parsed.fragment:
        raise ConfigError("server.public_base_url must not include credentials, query, or fragment")
    host = sanitize_host_header(parsed.netloc)
    if not host:
        raise ConfigError("server.public_base_url has an invalid host")
    clean_path = parsed.path.rstrip("/")
    return f"{scheme}://{host}{clean_path}"


def _parse_bool_env(name: str, default: bool) -> bool:
    raw = os.environ.get(name)
    if raw is None:
        return default
    normalized = raw.strip().lower()
    if normalized in {"1", "true", "yes", "on"}:
        return True
    if normalized in {"0", "false", "no", "off"}:
        return False
    return default


def resolve_server_security(config: dict[str, Any] | None) -> dict[str, Any]:
    """Resolve effective server CORS, proxy, auth, and WS publish settings."""
    server = (config or {}).get("server") or {}
    if not isinstance(server, dict):
        server = {}

    raw_origins = server.get("allowed_origins") or []
    env_origins = os.environ.get("HC_ALLOWED_ORIGINS")
    if env_origins is not None:
        raw_origins = [item.strip() for item in env_origins.split(",") if item.strip()]
    allowed_origins: list[str] = []
    for item in raw_origins:
        norm = normalize_origin(item)
        if norm and norm not in allowed_origins:
            allowed_origins.append(norm)

    raw_proxies = server.get("trusted_proxies") or []
    env_proxies = os.environ.get("HC_TRUSTED_PROXIES")
    if env_proxies is not None:
        raw_proxies = [item.strip() for item in env_proxies.split(",") if item.strip()]
    trusted_proxies: list[str] = []
    for item in raw_proxies:
        try:
            net = str(ipaddress.ip_network(str(item).strip(), strict=False))
        except ValueError:
            continue
        if net not in trusted_proxies:
            trusted_proxies.append(net)

    raw_base = os.environ.get("HC_PUBLIC_BASE_URL")
    if raw_base is None:
        raw_base = str(server.get("public_base_url") or "")
    try:
        public_base_url = _normalize_public_base_url(raw_base) if str(raw_base).strip() else ""
    except ConfigError:
        public_base_url = ""

    auth_cfg = server.get("auth") if isinstance(server.get("auth"), dict) else {}
    auth_enabled = _parse_bool_env("HC_AUTH_ENABLED", bool(auth_cfg.get("enabled", True)))
    auth_token = os.environ.get("HC_AUTH_TOKEN")
    if auth_token is None:
        auth_token = str(auth_cfg.get("token") or "")
    else:
        auth_token = auth_token.strip()
    auth_require_loopback = _parse_bool_env(
        "HC_AUTH_REQUIRE_LOOPBACK", bool(auth_cfg.get("require_on_loopback", False))
    )
    cookie_name = str(auth_cfg.get("cookie_name") or "hc_teleop_session").strip()
    if not _COOKIE_NAME_RE.fullmatch(cookie_name):
        cookie_name = "hc_teleop_session"

    ws_pub_cfg = (
        server.get("ws_ros_publish") if isinstance(server.get("ws_ros_publish"), dict) else {}
    )
    ws_ros_publish_enabled = _parse_bool_env(
        "HC_WS_ROS_PUBLISH_ENABLED", bool(ws_pub_cfg.get("enabled", False))
    )
    raw_topics = ws_pub_cfg.get("allowed_topics") or []
    env_topics = os.environ.get("HC_WS_ROS_PUBLISH_TOPICS")
    if env_topics is not None:
        raw_topics = [item.strip() for item in env_topics.split(",") if item.strip()]
    ws_ros_publish_topics = tuple(
        dict.fromkeys(str(t).strip() for t in raw_topics if str(t).strip().startswith("/"))
    )
    raw_topic_types = ws_pub_cfg.get("allowed_topic_types") or {}
    ws_ros_publish_topic_types: dict[str, str] = {}
    if isinstance(raw_topic_types, dict):
        for k, v in raw_topic_types.items():
            ks = str(k).strip()
            vs = str(v).strip()
            if ks.startswith("/") and vs.count("/") == 2:
                ws_ros_publish_topic_types[ks] = vs

    enable_generic_storage = _parse_bool_env(
        "HC_ENABLE_GENERIC_STORAGE", bool(server.get("enable_generic_storage", True))
    )

    return {
        "enable_generic_storage": enable_generic_storage,
        "allowed_origins": tuple(allowed_origins),
        "trusted_proxies": tuple(trusted_proxies),
        "public_base_url": public_base_url,
        "auth_enabled": auth_enabled,
        "auth_token": auth_token,
        "auth_require_loopback": auth_require_loopback,
        "auth_cookie_name": cookie_name,
        "ws_ros_publish_enabled": ws_ros_publish_enabled,
        "ws_ros_publish_topics": ws_ros_publish_topics,
        "ws_ros_publish_topic_types": ws_ros_publish_topic_types,
    }


def effective_request_origin(request: Any, security: dict[str, Any]) -> tuple[str, str]:
    """Return (scheme, host), honoring X-Forwarded-* only from trusted_proxies."""
    req_scheme = (getattr(request, "scheme", None) or "http").lower()
    if req_scheme not in ("http", "https"):
        req_scheme = "http"
    req_host = sanitize_host_header(getattr(request, "host", "")) or str(getattr(request, "host", "") or "")
    remote = getattr(request, "remote", None)
    headers = getattr(request, "headers", {})
    if is_trusted_proxy(remote, security.get("trusted_proxies") or ()):
        fwd_proto = str(headers.get("X-Forwarded-Proto", "")).split(",", 1)[0].strip().lower()
        if fwd_proto in ("http", "https"):
            req_scheme = fwd_proto
        fwd_host = sanitize_host_header(headers.get("X-Forwarded-Host"))
        if fwd_host:
            req_host = fwd_host
    return req_scheme, req_host


def is_origin_allowed(request: Any, origin_header: str, security: dict[str, Any]) -> bool:
    """Return True iff origin_header matches same-origin or server.allowed_origins."""
    norm = normalize_origin(origin_header)
    if not norm:
        return False
    allowed = set(security.get("allowed_origins") or ())
    if norm in allowed:
        return True
    req_scheme = (getattr(request, "scheme", None) or "http").lower()
    req_host = sanitize_host_header(getattr(request, "host", ""))
    if req_scheme in ("http", "https") and req_host and norm == f"{req_scheme}://{req_host}":
        return True
    eff_scheme, eff_host = effective_request_origin(request, security)
    eff_host_clean = sanitize_host_header(eff_host)
    if eff_scheme in ("http", "https") and eff_host_clean and norm == f"{eff_scheme}://{eff_host_clean}":
        return True
    return False


def check_write_origin(
    request: Any, security: dict[str, Any], *, has_header_token: bool = False
) -> tuple[bool, str]:
    """Validate Origin/Referer/Sec-Fetch-Site for non-idempotent requests."""
    headers = getattr(request, "headers", {})
    origin = headers.get("Origin")
    if origin is not None:
        if is_origin_allowed(request, origin, security):
            return True, ""
        return False, "origin mismatch"

    sec_fetch_site = str(headers.get("Sec-Fetch-Site", "")).strip().lower()
    if sec_fetch_site and sec_fetch_site not in ("same-origin", "none"):
        return False, "cross-site request rejected"

    referer = headers.get("Referer")
    if referer:
        try:
            parsed = urlsplit(str(referer).strip())
            ref_origin = f"{parsed.scheme}://{parsed.netloc}" if parsed.scheme and parsed.netloc else ""
        except ValueError:
            ref_origin = ""
        if ref_origin and is_origin_allowed(request, ref_origin, security):
            return True, ""
        return False, "referer mismatch"

    if has_header_token:
        return True, ""
    if headers.get("Sec-Fetch-Mode"):
        return False, "missing Origin header"
    if is_loopback_remote(getattr(request, "remote", None)) and not headers.get("X-Forwarded-For"):
        return True, ""
    return False, "missing Origin header on non-loopback request"


class ConfigError(ValueError):
    pass


def isolated_control_process_enabled(_ros_config: dict[str, Any] | None = None) -> bool:
    """Isolated control worker process is permanently enforced and cannot be disabled."""
    return True


def _merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    result = copy.deepcopy(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _merge(result[key], value)
        else:
            result[key] = copy.deepcopy(value)
    return result


_INT_STRING_RE = re.compile(r"^[+-]?\d+$")


def _require_int_field(raw: Any, default: int, field_name: str) -> int:
    if raw is None:
        return default
    if isinstance(raw, bool):
        raise ConfigError(f"{field_name} must be an integer")
    if isinstance(raw, int):
        return raw
    if isinstance(raw, float):
        if not math.isfinite(raw) or not raw.is_integer():
            raise ConfigError(f"{field_name} must be a finite integer")
        return int(raw)
    if isinstance(raw, str):
        stripped = raw.strip()
        if not _INT_STRING_RE.fullmatch(stripped):
            raise ConfigError(f"{field_name} must be an integer")
        return int(stripped)
    raise ConfigError(f"{field_name} must be an integer")


def _port(value: Any, path: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not 0 < value < 65536:
        raise ConfigError(f"{path} must be an integer between 1 and 65535")
    return value


def validate_config(config: dict[str, Any]) -> dict[str, Any]:
    if not isinstance(config, dict):
        raise ConfigError("configuration root must be an object")
    value = _merge(DEFAULT_CONFIG, config)

    simulation = value.get("simulation")
    if not isinstance(simulation, dict):
        raise ConfigError("simulation must be an object")
    for key in ("headless", "with_control", "debug_joints"):
        if not isinstance(simulation.get(key), bool):
            raise ConfigError(f"simulation.{key} must be boolean")

    timeout = simulation.get("startup_timeout_sec")
    if (
        isinstance(timeout, bool)
        or not isinstance(timeout, (int, float))
        or not math.isfinite(timeout)
        or not 0 < timeout <= 600
    ):
        raise ConfigError("simulation.startup_timeout_sec must be between 0 and 600 seconds")

    web_pose_hz = value["vr"].get("web_pose_hz", 10.0)
    if (
        isinstance(web_pose_hz, bool)
        or not isinstance(web_pose_hz, (int, float))
        or not math.isfinite(web_pose_hz)
        or not 0 < web_pose_hz <= 60
    ):
        raise ConfigError("vr.web_pose_hz must be between 0 and 60")
    value["vr"]["web_pose_hz"] = float(web_pose_hz)

    profile_config = value.get("robot_profiles")
    if not isinstance(profile_config, dict):
        raise ConfigError("robot_profiles must be an object")
    profile_root = profile_config.get("root")
    if not isinstance(profile_root, str) or not profile_root.strip():
        raise ConfigError("robot_profiles.root must be a non-empty path")
    active_profile = profile_config.get("active", "")
    if not isinstance(active_profile, str):
        raise ConfigError("robot_profiles.active must be a string")
    if active_profile and (
        len(active_profile) > 64
        or not active_profile[0].isalnum()
        or any(
            not (character.isascii() and (character.isalnum() or character in "_.-"))
            for character in active_profile
        )
    ):
        raise ConfigError("robot_profiles.active contains invalid characters")

    domain_id = value["ros"].get("domain_id", 0)
    if isinstance(domain_id, bool) or not isinstance(domain_id, int) or not (0 <= domain_id <= 232):
        raise ConfigError("ros.domain_id must be an integer between 0 and 232")
    value["ros"]["domain_id"] = domain_id
    # Isolated control process is permanently hardcoded to True and not user-editable.
    if "isolated_control_process" in value["ros"] and type(value["ros"]["isolated_control_process"]) is not bool:
        raise ConfigError("ros.isolated_control_process must be boolean")
    value["ros"]["isolated_control_process"] = True

    safety = value.get("safety")
    if not isinstance(safety, dict):
        raise ConfigError("safety must be an object")
    raw_stop_topic = safety.get("stop_topic", "/control/emergency_stop")
    if not isinstance(raw_stop_topic, str):
        raise ConfigError("safety.stop_topic must be a string")
    stop_topic = raw_stop_topic.strip() or "/control/emergency_stop"
    if (
        not stop_topic.startswith("/")
        or stop_topic == "/"
        or len(stop_topic) > 256
        or "//" in stop_topic
        or not re.fullmatch(r"/[A-Za-z0-9_~/{}-]+", stop_topic)
    ):
        raise ConfigError("safety.stop_topic must be a valid absolute ROS topic starting with /")
    safety["stop_topic"] = stop_topic

    command_mux = value["ros"].get("command_mux")
    if not isinstance(command_mux, dict):
        raise ConfigError("ros.command_mux must be an object")
    source = str(command_mux.get("source", "vr")).strip().lower()
    if source not in {"vr", "exoskeleton", "motion"}:
        raise ConfigError("ros.command_mux.source must be vr, exoskeleton or motion")
    command_mux["source"] = source
    command_mux["enabled"] = bool(command_mux.get("enabled", True))
    command_mux.setdefault("motion_topic", "/control/motion/joint_targets")
    command_mux.setdefault("motion_permit_topic", "/control/motion/permit")
    mux_topics = []
    for key in (
        "vr_topic",
        "motion_topic",
        "motion_permit_topic",
        "exoskeleton_topic",
        "output_topic",
        "control_source_topic",
        "hardware_enable_topic",
    ):
        topic = str(command_mux.get(key, "")).strip()
        if not topic.startswith("/"):
            raise ConfigError(f"ros.command_mux.{key} must start with /")
        command_mux[key] = topic
        mux_topics.append(topic)
    if len(set(mux_topics)) != len(mux_topics):
        raise ConfigError("ros.command_mux topics must be different")
    if command_mux["hardware_enable_topic"] in {
        "/control/teleop/enabled", value.get("safety", {}).get("stop_topic", "/control/emergency_stop")
    }:
        raise ConfigError("hardware_enable_topic must differ from VR enable and emergency stop")
    expected_joints = command_mux.get("expected_joints", [])
    if not isinstance(expected_joints, list) or any(
        not isinstance(joint, str) or not joint.strip() for joint in expected_joints
    ):
        raise ConfigError("ros.command_mux.expected_joints must be a list of non-empty strings")
    cleaned_joints = [joint.strip() for joint in expected_joints]
    if len(set(cleaned_joints)) != len(cleaned_joints):
        raise ConfigError("ros.command_mux.expected_joints must not contain duplicate joint names")
    command_mux["expected_joints"] = cleaned_joints

    server = value.get("server")
    if not isinstance(server, dict):
        raise ConfigError("server must be an object")
    host = server.get("host")
    if not isinstance(host, str) or not host.strip():
        raise ConfigError("server.host must be a non-empty string")
    server["host"] = host.strip()
    _port(server.get("port"), "server.port")
    if "enable_generic_storage" in server and type(server["enable_generic_storage"]) is not bool:
        raise ConfigError("server.enable_generic_storage must be boolean")
    if "allowed_origins" in server:
        raw_origins = server["allowed_origins"]
        if not isinstance(raw_origins, list):
            raise ConfigError("server.allowed_origins must be an array")
        norm_origins: list[str] = []
        for idx, item in enumerate(raw_origins):
            if not isinstance(item, str) or item.strip() == "*":
                raise ConfigError(f"server.allowed_origins[{idx}] must be a concrete origin (wildcard * is forbidden)")
            norm = normalize_origin(item)
            if not norm:
                raise ConfigError(f"server.allowed_origins[{idx}] must be a valid http:// or https:// origin")
            if norm not in norm_origins:
                norm_origins.append(norm)
        server["allowed_origins"] = norm_origins
    if "trusted_proxies" in server:
        raw_proxies = server["trusted_proxies"]
        if not isinstance(raw_proxies, list):
            raise ConfigError("server.trusted_proxies must be an array")
        norm_proxies: list[str] = []
        for idx, item in enumerate(raw_proxies):
            if not isinstance(item, str) or not item.strip():
                raise ConfigError(f"server.trusted_proxies[{idx}] must be an IP or CIDR string")
            try:
                net = str(ipaddress.ip_network(item.strip(), strict=False))
            except ValueError as exc:
                raise ConfigError(f"server.trusted_proxies[{idx}] is invalid: {exc}") from exc
            if net not in norm_proxies:
                norm_proxies.append(net)
        server["trusted_proxies"] = norm_proxies
    if "public_base_url" in server:
        raw_base = server["public_base_url"]
        if not isinstance(raw_base, str):
            raise ConfigError("server.public_base_url must be a string")
        server["public_base_url"] = _normalize_public_base_url(raw_base) if raw_base.strip() else ""
    if "auth" in server:
        auth_cfg = server["auth"]
        if not isinstance(auth_cfg, dict):
            raise ConfigError("server.auth must be an object")
        for bool_key in ("enabled", "require_on_loopback"):
            if bool_key in auth_cfg and type(auth_cfg[bool_key]) is not bool:
                raise ConfigError(f"server.auth.{bool_key} must be boolean")
        if "token" in auth_cfg and not isinstance(auth_cfg["token"], str):
            raise ConfigError("server.auth.token must be a string")
        if "cookie_name" in auth_cfg:
            cname = auth_cfg["cookie_name"]
            if not isinstance(cname, str) or not _COOKIE_NAME_RE.fullmatch(cname.strip()):
                raise ConfigError("server.auth.cookie_name must be 1..64 ASCII token characters")
            auth_cfg["cookie_name"] = cname.strip()
    if "ws_ros_publish" in server:
        ws_pub = server["ws_ros_publish"]
        if not isinstance(ws_pub, dict):
            raise ConfigError("server.ws_ros_publish must be an object")
        if "enabled" in ws_pub and type(ws_pub["enabled"]) is not bool:
            raise ConfigError("server.ws_ros_publish.enabled must be boolean")
        if "allowed_topics" in ws_pub:
            topics = ws_pub["allowed_topics"]
            if not isinstance(topics, list) or any(
                not isinstance(t, str) or not t.strip().startswith("/") for t in topics
            ):
                raise ConfigError("server.ws_ros_publish.allowed_topics must be an array of /topic strings")
            ws_pub["allowed_topics"] = [t.strip() for t in topics]
        if "allowed_topic_types" in ws_pub:
            ttypes = ws_pub["allowed_topic_types"]
            if not isinstance(ttypes, dict) or any(
                not isinstance(k, str)
                or not k.strip().startswith("/")
                or not isinstance(v, str)
                or v.strip().count("/") != 2
                for k, v in ttypes.items()
            ):
                raise ConfigError(
                    "server.ws_ros_publish.allowed_topic_types must map /topic to package/msg/Type"
                )
            ws_pub["allowed_topic_types"] = {k.strip(): v.strip() for k, v in ttypes.items()}
    _port(value["vr"]["pose_port"], "vr.pose_port")
    _port(value["vr"]["discovery_port"], "vr.discovery_port")
    _port(value["vr"]["outbound_port"], "vr.outbound_port")
    hand_port = value["vr"].get("hand_port", 5008)
    if isinstance(hand_port, bool) or not isinstance(hand_port, int) or not 0 <= hand_port < 65536:
        raise ConfigError("vr.hand_port must be an integer between 0 and 65535")
    if hand_port and hand_port in {value["vr"]["pose_port"], value["vr"]["discovery_port"]}:
        raise ConfigError("vr.hand_port must differ from vr.pose_port and vr.discovery_port")
    value["vr"]["hand_port"] = hand_port
    timeout = value["vr"]["pose_timeout_ms"]
    if (
        isinstance(timeout, bool)
        or not isinstance(timeout, (int, float))
        or not math.isfinite(timeout)
        or timeout < 50
    ):
        raise ConfigError("vr.pose_timeout_ms must be finite and at least 50")
    value["vr"]["data_topic"] = "/vrdata"
    value["vr"]["hand_data_topic"] = "/vrhand"
    for obsolete in (
        "publish_pose_to_ros",
        "publish_input_to_ros",
        "pose_topics",
        "input_topics",
        "event_topic",
    ):
        value["vr"].pop(obsolete, None)

    subscriptions = value["ros"].get("subscriptions", [])
    if not isinstance(subscriptions, list):
        raise ConfigError("ros.subscriptions must be an array")
    seen: set[str] = set()
    normalized = []
    for index, item in enumerate(subscriptions):
        if not isinstance(item, dict):
            raise ConfigError(f"ros.subscriptions[{index}] must be an object")
        topic = item.get("topic", "")
        msg_type = item.get("type", "")
        if not isinstance(topic, str) or not topic.startswith("/"):
            raise ConfigError(f"ros.subscriptions[{index}].topic must start with /")
        if not isinstance(msg_type, str) or msg_type.count("/") != 2:
            raise ConfigError(
                f"ros.subscriptions[{index}].type must look like package/msg/Type"
            )
        if topic in seen:
            raise ConfigError(f"duplicate ROS subscription: {topic}")
        seen.add(topic)
        outputs = item.get("outputs", ["websocket"])
        if not isinstance(outputs, list) or any(
            output not in ("websocket", "udp", "record") for output in outputs
        ):
            raise ConfigError(
                f"ros.subscriptions[{index}].outputs may only contain websocket, udp or record"
            )
        max_hz = item.get("max_hz", 0)
        if (
            isinstance(max_hz, bool)
            or not isinstance(max_hz, (int, float))
            or not math.isfinite(max_hz)
            or max_hz < 0
        ):
            raise ConfigError(f"ros.subscriptions[{index}].max_hz must be finite and >= 0")
        event_max_hz = item.get("event_max_hz", 0)
        if (
            isinstance(event_max_hz, bool)
            or not isinstance(event_max_hz, (int, float))
            or not math.isfinite(event_max_hz)
            or event_max_hz < 0
        ):
            raise ConfigError(
                f"ros.subscriptions[{index}].event_max_hz must be finite and >= 0"
            )
        qos_reliability = item.get("qos_reliability")
        if qos_reliability is not None and qos_reliability not in ("best_effort", "reliable"):
            raise ConfigError(f"ros.subscriptions[{index}].qos_reliability must be best_effort or reliable")
        description = item.get("description", "")
        if not isinstance(description, str) or len(description) > 500:
            raise ConfigError(f"ros.subscriptions[{index}].description must be a string of at most 500 characters")
        normalized.append(
            {
                "topic": topic,
                "description": description,
                "type": msg_type,
                "enabled": bool(item.get("enabled", True)),
                "outputs": outputs,
                "max_hz": float(max_hz),
                "event_max_hz": float(event_max_hz),
            }
        )
        if qos_reliability is not None:
            normalized[-1]["qos_reliability"] = qos_reliability
    value["ros"]["subscriptions"] = normalized
    mux = value["ros"].setdefault("command_mux", {})
    mux.setdefault("motion_topic", "/control/motion/joint_targets")
    timeout = mux.setdefault("hardware_ready_timeout_sec", 0.5)
    if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or timeout <= 0:
        raise ConfigError("hardware_ready_timeout_sec must be positive and finite")
    if not isinstance(mux["motion_topic"], str) or not mux["motion_topic"].startswith("/"):
        raise ConfigError("motion_topic must be an absolute ROS topic")
    recording = value["ros"].get("recording")
    if not isinstance(recording, dict):
        raise ConfigError("ros.recording must be an object")
    directory = recording.get("directory")
    if not isinstance(directory, str) or not directory.strip():
        raise ConfigError("ros.recording.directory must be a non-empty path")
    corrections = recording.setdefault('corrections', {})
    if not isinstance(corrections, dict):
        raise ConfigError('recording.corrections must be an object')
    for key, default, lower, upper in (
        ('prepared_slots', 4, 2, 16), ('action_queue_items', 4096, 64, 65536),
        ('total_queue_bytes', 268435456, 8388608, 2147483648),
        ('observation_cache_bytes', 67108864, 1048576, 536870912)):
        number = corrections.setdefault(key, default)
        if type(number) is not int or not lower <= number <= upper:
            raise ConfigError('recording.corrections.'+key+' is outside supported bounds')
    for key, default in (('observation_max_age_sec', .25), ('late_message_sec', .2), ('long_gap_sec', .2)):
        number = corrections.setdefault(key, default)
        if (
            isinstance(number, bool)
            or not isinstance(number, (float, int))
            or not math.isfinite(number)
            or not .01 <= number <= 2.
        ):
            raise ConfigError('recording.corrections.'+key+' must be between .01 and 2 seconds')
    from .recording.recording_grips import hand_selection
    try:
        hand_selection(recording.get('record_hands'))
    except ValueError as exc:
        raise ConfigError(str(exc)) from exc
    sources = recording.setdefault("action_sources", [])
    if not isinstance(sources, list):
        raise ConfigError("action_sources must be a list")
    used_topics, used_names = set(), set()
    for item in sources:
        if not isinstance(item, dict) or set(item) != {"topic", "names", "units", "max_age_sec"}:
            raise ConfigError("action_sources requires topic, names, units, max_age_sec")
        if not isinstance(item['topic'], str) or not item['topic'].startswith('/') or item['topic'] in used_topics | {'/action/joint_states', '/observation/joint_states'}:
            raise ConfigError("invalid or duplicate action topic")
        if not isinstance(item['names'], list) or not item['names'] or any(not isinstance(n,str) or not n for n in item['names']):
            raise ConfigError("action source names must be nonempty strings")
        if len(set(item['names'])) != len(item['names']) or used_names.intersection(item['names']):
            raise ConfigError("duplicate action joint names")
        if not isinstance(item['units'], list) or len(item['units']) != len(item['names']) or any(u not in {'rad', 'm', 'unitless'} for u in item['units']):
            raise ConfigError("action source units must match names")
        age = item['max_age_sec']
        if isinstance(age, bool) or not isinstance(age, (int,float)) or not math.isfinite(age) or age <= 0:
            raise ConfigError("action source max_age_sec must be positive and finite")
        used_topics.add(item['topic'])
        used_names.update(item['names'])
    recording_format = recording.get("format", "mcap")
    if recording_format not in ("mcap", "lerobot", "both", "mcap_mp4"):
        raise ConfigError("ros.recording.format must be mcap, lerobot, both or mcap_mp4")
    lerobot_fps = recording.get("lerobot_fps", 15)
    if isinstance(lerobot_fps, bool) or not isinstance(lerobot_fps, int) or not 1 <= lerobot_fps <= 60:
        raise ConfigError("ros.recording.lerobot_fps must be an integer from 1 to 60")
    lerobot_task = recording.get("lerobot_task", "遥操作")
    if not isinstance(lerobot_task, str) or not lerobot_task.strip() or len(lerobot_task) > 500:
        raise ConfigError("ros.recording.lerobot_task must be a non-empty string of at most 500 characters")
    recording.update(format=recording_format, lerobot_fps=lerobot_fps, lerobot_task=lerobot_task.strip())
    if "storage" in recording:
        storage_cfg = recording.get("storage")
        if not isinstance(storage_cfg, dict):
            raise ConfigError("ros.recording.storage must be an object")
        from .storage_guard import VALID_BUNDLE_SOURCE_POLICIES

        _valid_storage_keys = {
            "enabled",
            "warn_free_gb",
            "warn_free_pct",
            "block_start_free_gb",
            "block_start_free_pct",
            "auto_stop_free_gb",
            "auto_stop_free_pct",
            "bundle_source_policy",
            "bundle_source_keep_count",
            "bundle_source_max_age_hours",
            "bundle_source_max_gb",
            "bundle_source_verify_sha256",
            "bundle_sidecar_max_age_hours",
            "log_rotation_enabled",
            "log_max_age_days",
            "log_max_sessions",
            "log_max_total_mb",
            "log_active_grace_sec",
            "check_interval_sec",
            "sweep_interval_sec",
        }
        unknown_storage_keys = sorted(set(storage_cfg) - _valid_storage_keys)
        if unknown_storage_keys:
            raise ConfigError(
                "Unknown ros.recording.storage setting(s): " + ", ".join(unknown_storage_keys)
            )

        for bkey in ("enabled", "bundle_source_verify_sha256", "log_rotation_enabled"):
            if bkey in storage_cfg and storage_cfg[bkey] is not None:
                if not isinstance(storage_cfg[bkey], bool):
                    raise ConfigError(f"ros.recording.storage.{bkey} must be a boolean")

        if "bundle_source_policy" in storage_cfg and storage_cfg["bundle_source_policy"] is not None:
            if not isinstance(storage_cfg["bundle_source_policy"], str):
                raise ConfigError("ros.recording.storage.bundle_source_policy must be a string")
            pol_val = storage_cfg["bundle_source_policy"].strip().lower()
            if pol_val not in VALID_BUNDLE_SOURCE_POLICIES:
                raise ConfigError(
                    "ros.recording.storage.bundle_source_policy must be one of: "
                    + ", ".join(sorted(VALID_BUNDLE_SOURCE_POLICIES))
                )
            storage_cfg["bundle_source_policy"] = pol_val
        for key in (
            "warn_free_gb",
            "warn_free_pct",
            "block_start_free_gb",
            "block_start_free_pct",
            "auto_stop_free_gb",
            "auto_stop_free_pct",
            "bundle_source_max_age_hours",
            "bundle_source_max_gb",
            "bundle_sidecar_max_age_hours",
            "log_max_age_days",
            "log_max_total_mb",
            "log_active_grace_sec",
        ):
            if key in storage_cfg and storage_cfg[key] is not None:
                num = storage_cfg[key]
                if isinstance(num, bool) or not isinstance(num, (int, float)) or not math.isfinite(num) or num < 0:
                    raise ConfigError(f"ros.recording.storage.{key} must be a non-negative number")
        for key, lo, hi in (
            ("check_interval_sec", 1.0, 300.0),
            ("sweep_interval_sec", 10.0, 86400.0),
        ):
            if key in storage_cfg and storage_cfg[key] is not None:
                num = storage_cfg[key]
                if (
                    isinstance(num, bool)
                    or not isinstance(num, (int, float))
                    or not math.isfinite(num)
                    or not (lo <= float(num) <= hi)
                ):
                    raise ConfigError(f"ros.recording.storage.{key} must be a number between {lo} and {hi}")
        for key in ("bundle_source_keep_count", "log_max_sessions"):
            if key in storage_cfg and storage_cfg[key] is not None:
                num = storage_cfg[key]
                if isinstance(num, bool) or not isinstance(num, int) or num < 0:
                    raise ConfigError(f"ros.recording.storage.{key} must be a non-negative integer")
    cam_config = value.get("camera", {})
    if isinstance(cam_config, dict):
        cam_config["enabled"] = bool(cam_config.get("enabled", False))
        cam_config["source"] = str(cam_config.get("source", "ros"))
        cam_topic = str(cam_config.get("topic", "/observation/cameras/head/color/compressed")).strip()
        if cam_topic and not cam_topic.startswith("/"):
            cam_topic = "/" + cam_topic
        cam_config["topic"] = cam_topic or "/observation/cameras/head/color/compressed"
        custom_topic = str(cam_config.get("custom_topic", "")).strip()
        if custom_topic and not custom_topic.startswith("/"):
            custom_topic = "/" + custom_topic
        cam_config["custom_topic"] = custom_topic
        cam_config["width"] = _require_int_field(cam_config.get("width"), 640, "camera.width")
        cam_config["height"] = _require_int_field(cam_config.get("height"), 400, "camera.height")
        cam_config["fps"] = _require_int_field(cam_config.get("fps"), 30, "camera.fps")
        if cam_config["width"] < 2 or cam_config["height"] < 2:
            raise ConfigError("camera width and height must be at least 2")
        if cam_config["fps"] < 1 or cam_config["fps"] > 60:
            raise ConfigError("camera fps must be between 1 and 60")
        cam_config["codec"] = str(cam_config.get("codec", "H264")).upper()
        if cam_config["codec"] not in {"H264", "VP8"}:
            raise ConfigError("camera codec must be H264 or VP8")
        def validate_media_options(options, path, materialize=False):
            backend = options.get("encoder_backend", cam_config.get("encoder_backend", "x264"))
            if not isinstance(backend, str) or backend not in {"auto", "x264", "nvenc", "jetson"}:
                raise ConfigError(path + ".encoder_backend must be auto, x264, nvenc or jetson")
            dscp = options.get("dscp", cam_config.get("dscp"))
            if dscp is not None and (isinstance(dscp, bool) or not isinstance(dscp, int) or not 0 <= dscp <= 63):
                raise ConfigError(path + ".dscp must be null or an integer from 0 to 63")
            fec = options.get("fec", cam_config.get("fec", {}))
            if not isinstance(fec, dict):
                raise ConfigError(path + ".fec must be an object")
            enabled = fec.get("enabled", False)
            group = fec.get("group_size", 5)
            ratio = fec.get("media_bitrate_ratio", 0.8)
            if not isinstance(enabled, bool):
                raise ConfigError(path + ".fec.enabled must be boolean")
            if isinstance(group, bool) or not isinstance(group, int) or not 1 <= group <= 10:
                raise ConfigError(path + ".fec.group_size must be an integer from 1 to 10")
            if isinstance(ratio, bool) or not isinstance(ratio, (int, float)) or not math.isfinite(ratio) or not .25 <= ratio <= .9:
                raise ConfigError(path + ".fec.media_bitrate_ratio must be finite and between .25 and .9")
            if materialize or "fec" in options:
                options["fec"] = {**fec, "enabled": enabled, "group_size": group,
                                  "media_bitrate_ratio": ratio}
            if materialize:
                options.update(encoder_backend=backend, dscp=dscp)
        def validate_h264_dimensions(options, path):
            if options["codec"] != "H264":
                return
            width, height, fps = options["width"], options["height"], options["fps"]
            mb_width, mb_height = (width + 15) // 16, (height + 15) // 16
            # Both aiortc SDP profiles and encoder currently advertise level 3.1.
            if (width % 2 or height % 2 or mb_width * mb_height > 3600
                    or mb_width * mb_height * fps > 108000
                    or mb_width > 169 or mb_height > 169):
                raise ConfigError(path + " exceeds supported H264 level 3.1 / yuv420p dimensions or frame rate (e.g. 1280x720 at 30 FPS)")
        validate_h264_dimensions(cam_config, "camera")
        validate_media_options(cam_config, "camera", materialize=True)
        streams = cam_config.get("streams", [])
        if not isinstance(streams, list):
            raise ConfigError("camera.streams must be a list")
        normalized_streams = []
        stream_ids = set()
        for index, item in enumerate(streams):
            if not isinstance(item, dict):
                raise ConfigError(f"camera.streams[{index}] must be an object")
            stream_id = str(item.get("id", f"camera_{index + 1}")).strip()
            if not stream_id or any(
                not (character.isalnum() or character in "_-")
                for character in stream_id
            ):
                raise ConfigError(
                    f"camera.streams[{index}].id may only contain letters, numbers, _ and -"
                )
            if stream_id in stream_ids:
                raise ConfigError(f"duplicate camera stream id: {stream_id}")
            stream_ids.add(stream_id)
            stream_topic = str(item.get("topic", "")).strip()
            if stream_topic and not stream_topic.startswith("/"):
                stream_topic = "/" + stream_topic
            if not stream_topic:
                raise ConfigError(f"camera.streams[{index}].topic is required")
            subscription = next((s for s in normalized if s["topic"] == stream_topic), None)
            message_type = str(item.get("type") or (subscription or {}).get("type") or (
                "sensor_msgs/msg/CompressedImage" if stream_topic.endswith("/compressed")
                else "sensor_msgs/msg/Image"
            ))
            if message_type not in {"sensor_msgs/msg/Image", "sensor_msgs/msg/CompressedImage"}:
                raise ConfigError(f"camera.streams[{index}].type must be Image or CompressedImage")
            if subscription and subscription["type"] != message_type:
                raise ConfigError(f"camera topic type conflicts with ROS subscription: {stream_topic}")
            stream_width = _require_int_field(item.get("width"), cam_config["width"], f"camera.streams[{index}].width")
            stream_height = _require_int_field(item.get("height"), cam_config["height"], f"camera.streams[{index}].height")
            stream_fps = _require_int_field(item.get("fps"), cam_config["fps"], f"camera.streams[{index}].fps")
            stream_codec = str(item.get("codec", cam_config["codec"])).upper()
            if stream_width < 2 or stream_height < 2:
                raise ConfigError(
                    f"camera.streams[{index}] width and height must be at least 2"
                )
            if stream_fps < 1 or stream_fps > 60:
                raise ConfigError(
                    f"camera.streams[{index}] fps must be between 1 and 60"
                )
            if stream_codec not in {"H264", "VP8"}:
                raise ConfigError(
                    f"camera.streams[{index}] codec must be H264 or VP8"
                )
            validate_h264_dimensions({"width": stream_width, "height": stream_height,
                                      "fps": stream_fps, "codec": stream_codec},
                                     f"camera.streams[{index}]")
            validate_media_options(item, f"camera.streams[{index}]")
            normalized_streams.append(
                {
                    **item,
                    "id": stream_id,
                    "name": str(item.get("name", stream_id)).strip() or stream_id,
                    "topic": stream_topic,
                    "type": message_type,
                    "custom_topic": "",
                    "enabled": bool(item.get("enabled", True)),
                    "width": stream_width,
                    "height": stream_height,
                    "fps": stream_fps,
                    "codec": stream_codec,
                }
            )
        cam_config["streams"] = normalized_streams
        # Projection does not require recording or JSON/WebSocket image events.
        # Ensure a newly selected image topic actually reaches CameraService.
        if cam_config["enabled"] and cam_config["source"] == "ros":
            for stream in normalized_streams:
                if not stream["enabled"]:
                    continue
                subscription = next((s for s in normalized if s["topic"] == stream["topic"]), None)
                if subscription is None:
                    subscription = {"topic": stream["topic"], "type": stream["type"],
                                    "enabled": True, "outputs": [], "max_hz": 0.0, "event_max_hz": 0.0, "description": ""}
                    normalized.append(subscription)
                elif subscription["type"] != stream["type"]:
                    raise ConfigError(f"conflicting camera types for topic: {stream['topic']}")
    uploads = value.setdefault("uploads", {})
    if not isinstance(uploads, dict):
        raise ConfigError("uploads must be an object")
    for key in ("enabled", "auto_enqueue"):
        if not isinstance(uploads.setdefault(key, False), bool):
            raise ConfigError("uploads." + key + " must be boolean")
    for key, default in (("queue_directory", "../runtime/upload_queue"),
                         ("platform_base_url", ""), ("credential_ref", ""),
                         ("robot_id", ""), ("local_robot_id", ""), ("task_id", "")):
        if not isinstance(uploads.setdefault(key, default), str):
            raise ConfigError("uploads." + key + " must be string")
    if not uploads["queue_directory"].strip():
        raise ConfigError("uploads.queue_directory must be a non-empty path")
    if uploads["credential_ref"] and not uploads["credential_ref"].startswith(("env:", "file:")):
        raise ConfigError("uploads credentials must use env: or file: reference")
    for key, default in (("artifact_state_dir", "../runtime/artifact_state"),
                         ("upload_job_state_dir", "../runtime/recording_uploads")):
        if not isinstance(recording.setdefault(key, default), str) or not recording[key].strip():
            raise ConfigError("ros.recording." + key + " must be a non-empty path")
    intervention = value["ros"]["intervention"]
    if not isinstance(intervention, dict):
        raise ConfigError("ros.intervention must be an object")
    for key in ("legacy_topics", "automatic_recording"):
        if type(intervention[key]) is not bool:
            raise ConfigError("ros.intervention." + key + " must be boolean")
    intervention.setdefault("first_point_jump_rad", 0.50)
    intervention.setdefault("max_arm_acceleration_rad_s2", 3.0)
    for key in (
        "first_point_jump_rad",
        "max_target_error_rad",
        "max_arm_velocity_rad_s",
        "max_arm_acceleration_rad_s2",
    ):
        item = intervention[key]
        if type(item) not in (int, float) or not math.isfinite(item) or item <= 0:
            raise ConfigError("ros.intervention." + key + " must be finite and positive")
        intervention[key] = float(item)
    heartbeat_timeout = intervention.setdefault("peer_heartbeat_timeout_sec", 1.0)
    if (
        type(heartbeat_timeout) not in (int, float)
        or not math.isfinite(heartbeat_timeout)
        or not 0.3 <= heartbeat_timeout <= 5.0
    ):
        raise ConfigError(
            "ros.intervention.peer_heartbeat_timeout_sec must be between 0.3 and 5.0 seconds"
        )
    intervention["peer_heartbeat_timeout_sec"] = float(heartbeat_timeout)
    value["camera"] = cam_config
    return value


_GIT_HEAD_BYTES_CACHE: dict[str, tuple[tuple[int, int] | None, str, bytes | None]] = {}
_GIT_HEAD_BYTES_CACHE_LOCK = threading.Lock()


def _git_head_signature(git_parent: Path) -> tuple[int, int] | None:
    dot_git = git_parent / ".git"
    try:
        if dot_git.is_dir():
            gitdir = dot_git
        elif dot_git.is_file():
            raw_ref = dot_git.read_text(encoding="utf-8", errors="ignore").strip()
            if not raw_ref.startswith("gitdir:"):
                return None
            target = Path(raw_ref.split(":", 1)[1].strip())
            gitdir = target if target.is_absolute() else (git_parent / target).resolve()
        else:
            return None
        commondir = gitdir
        commondir_file = gitdir / "commondir"
        if commondir_file.is_file():
            rel_common = commondir_file.read_text(encoding="utf-8", errors="ignore").strip()
            if rel_common:
                cand = Path(rel_common)
                commondir = cand if cand.is_absolute() else (gitdir / cand).resolve()
        head_file = gitdir / "HEAD"
        head_stat = head_file.stat()
        max_mtime = head_stat.st_mtime_ns
        head_text = head_file.read_text(encoding="utf-8", errors="ignore").strip()
        if head_text.startswith("ref:"):
            ref_rel = head_text.split(":", 1)[1].strip()
            if ref_rel:
                for base in (gitdir, commondir):
                    ref_path = base / ref_rel
                    if ref_path.is_file():
                        max_mtime = max(max_mtime, ref_path.stat().st_mtime_ns)
                        break
        packed = commondir / "packed-refs"
        if packed.is_file():
            max_mtime = max(max_mtime, packed.stat().st_mtime_ns)
        return (max_mtime, head_stat.st_size)
    except OSError:
        return None


def _bounded_float(
    val: Any, *, low: float, high: float | None = None
) -> float | None:
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        return None
    f = float(val)
    if not math.isfinite(f) or f < low:
        return None
    if high is not None and f > high:
        return None
    return f


def _probe_git_head_bytes(path: Path) -> tuple[str, bytes | None]:
    """Probe Git HEAD baseline bytes for path.

    Returns (status, data) where status is one of:
      - 'ok': tracked in HEAD and non-empty bytes returned (cached)
      - 'untracked': Git responded normally that path is not in HEAD (cached)
      - 'no_git': path is outside any Git working tree
      - 'error': transient git timeout/failure (NEVER cached, must not snapshot dirty workspace)
    """
    resolved = path.resolve()
    git_parent: Path | None = None
    for parent in resolved.parents:
        if (parent / ".git").exists():
            git_parent = parent
            break
    if git_parent is None:
        return ("no_git", None)
    cache_key = str(resolved)
    sig = _git_head_signature(git_parent)
    if sig is not None:
        with _GIT_HEAD_BYTES_CACHE_LOCK:
            cached = _GIT_HEAD_BYTES_CACHE.get(cache_key)
        if cached is not None and cached[0] == sig:
            if len(cached) == 3:
                return (cached[1], cached[2])
            return ("ok" if cached[1] is not None else "untracked", cached[1])
    git_env = {**os.environ, "LC_ALL": "C", "LANGUAGE": "C"}
    try:
        top_proc = subprocess.run(
            ["git", "-C", str(git_parent), "rev-parse", "--show-toplevel"],
            capture_output=True,
            text=True,
            timeout=1.5,
            check=False,
            env=git_env,
        )
        if top_proc.returncode != 0 or not top_proc.stdout.strip():
            return ("error", None)
        toplevel = Path(top_proc.stdout.strip()).resolve()
        rel_posix = resolved.relative_to(toplevel).as_posix()
        show_proc = subprocess.run(
            ["git", "-C", str(toplevel), "show", f"HEAD:{rel_posix}"],
            capture_output=True,
            timeout=1.5,
            check=False,
            env=git_env,
        )
    except (OSError, ValueError, subprocess.SubprocessError):
        return ("error", None)
    if show_proc.returncode == 0:
        status, result = "ok", show_proc.stdout
    else:
        stderr_lower = (show_proc.stderr or b"").decode("utf-8", errors="replace").lower()
        if any(
            hint in stderr_lower
            for hint in ("does not exist", "exists on disk, but not in", "invalid object name", "ambiguous argument 'head'")
        ):
            status, result = "untracked", None
        else:
            # e.g. git fatal: detected dubious ownership / index lock / repo corruption
            return ("error", None)
    if sig is not None:
        with _GIT_HEAD_BYTES_CACHE_LOCK:
            if len(_GIT_HEAD_BYTES_CACHE) >= 64:
                _GIT_HEAD_BYTES_CACHE.clear()
            _GIT_HEAD_BYTES_CACHE[cache_key] = (sig, status, result)
    return (status, result)


def _read_git_head_bytes(path: Path) -> bytes | None:
    return _probe_git_head_bytes(path)[1]


_DEFAULTS_SAVED_SHA_RE = re.compile(rb"^# hc-last-saved-sha256:\s*([0-9a-f]{64})\s*$", re.M)


def _sha256_hex(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _extract_defaults_saved_sha256(snapshot_bytes: bytes) -> str | None:
    match = _DEFAULTS_SAVED_SHA_RE.search(snapshot_bytes)
    return match.group(1).decode("ascii") if match else None


def _stamp_defaults_snapshot(factory_bytes: bytes, saved_mw_bytes: bytes) -> bytes:
    cleaned = _DEFAULTS_SAVED_SHA_RE.sub(b"", factory_bytes).rstrip(b"\r\n")
    marker = f"# hc-last-saved-sha256: {_sha256_hex(saved_mw_bytes)}\n".encode("ascii")
    return (cleaned + b"\n" + marker) if cleaned else marker


def _is_defaults_snapshot_stale(snapshot_bytes: bytes, current_mw_bytes: bytes) -> bool:
    saved_sha = _extract_defaults_saved_sha256(snapshot_bytes)
    if saved_sha is None:
        return False
    return _sha256_hex(current_mw_bytes) != saved_sha


def _is_profile_target_writable(path: Path) -> bool:
    try:
        parent_mode = path.parent.stat().st_mode
        if (parent_mode & 0o222) == 0 or not os.access(path.parent, os.W_OK):
            return False
        if path.exists():
            file_mode = path.stat().st_mode
            if (file_mode & 0o222) == 0 or not os.access(path, os.W_OK):
                return False
        return True
    except OSError:
        return False


def _should_use_profile_override(path: Path, override_path: Path | None) -> bool:
    from .host_state import site_root
    if path.parent.parent == site_root() / "robots":
        return True
    if os.environ.get("HC_PROFILE_READONLY_OVERRIDE", "").strip().lower() in {"1", "true", "yes", "on"}:
        return True
    if not _is_profile_target_writable(path):
        return True
    geteuid = getattr(os, "geteuid", None)
    if callable(geteuid) and geteuid() == 0:
        if override_path is not None and override_path.is_file():
            return True
        path_str = str(path)
        try:
            resolved_str = str(path.resolve())
        except OSError:
            resolved_str = path_str
        if (
            path_str.startswith(("/opt/", "/usr/"))
            or resolved_str.startswith(("/opt/", "/usr/"))
        ) and _probe_git_head_bytes(path)[0] == "no_git":
            return True
    return False


def resolve_safety_tuning_defaults(
    config: dict[str, Any],
    config_dir: Path,
    *,
    profile_override: str | None = None,
) -> dict[str, Any]:
    """Resolve factory safety, mux, and DAgger tuning defaults for one independent robot profile."""
    from .robot.robot_api import selected_profile_root
    from .robot.robot_profiles import RobotProfileError, validate_profile_id

    if profile_override is not None:
        try:
            active_id = validate_profile_id(profile_override)
        except RobotProfileError as exc:
            raise ConfigError(str(exc)) from exc
    else:
        raw_active = str(config.get("robot_profiles", {}).get("active") or "").strip()
        if raw_active:
            try:
                active_id = validate_profile_id(raw_active)
            except RobotProfileError:
                active_id = ""
        else:
            active_id = ""

    defaults: dict[str, Any] = {
        "safety.enabled": bool(DEFAULT_CONFIG["safety"]["enabled"]),
        "safety.stop_on_startup": bool(DEFAULT_CONFIG["safety"]["stop_on_startup"]),
        "vr.web_pose_hz": float(ROBOT_MIDDLEWARE_DEFAULTS["vr"]["web_pose_hz"]),
        "ros.command_mux.source": str(DEFAULT_CONFIG["ros"]["command_mux"]["source"]),
        "ros.command_mux.hardware_ready_timeout_sec": float(
            DEFAULT_CONFIG["ros"]["command_mux"]["hardware_ready_timeout_sec"]
        ),
        "ros.intervention.legacy_topics": bool(
            DEFAULT_CONFIG["ros"]["intervention"]["legacy_topics"]
        ),
        "ros.intervention.automatic_recording": bool(
            DEFAULT_CONFIG["ros"]["intervention"]["automatic_recording"]
        ),
        "ros.intervention.first_point_jump_rad": float(
            DEFAULT_CONFIG["ros"]["intervention"]["first_point_jump_rad"]
        ),
        "ros.intervention.max_target_error_rad": float(
            DEFAULT_CONFIG["ros"]["intervention"]["max_target_error_rad"]
        ),
        "ros.intervention.max_arm_velocity_rad_s": float(
            DEFAULT_CONFIG["ros"]["intervention"]["max_arm_velocity_rad_s"]
        ),
        "ros.intervention.max_arm_acceleration_rad_s2": float(
            DEFAULT_CONFIG["ros"]["intervention"]["max_arm_acceleration_rad_s2"]
        ),
        "ros.intervention.peer_heartbeat_timeout_sec": float(
            DEFAULT_CONFIG["ros"]["intervention"]["peer_heartbeat_timeout_sec"]
        ),
    }

    if active_id:
        try:
            proot = selected_profile_root(config, config_dir).resolve()
            candidate_dir = (proot / active_id).resolve()
            mw_path = candidate_dir / "middleware.yaml"
            snapshot_path = candidate_dir / ".middleware.defaults.yaml"
            if candidate_dir.parent == proot:
                git_status, raw_bytes = _probe_git_head_bytes(mw_path)
                if raw_bytes is None and snapshot_path.is_file():
                    snap_bytes = snapshot_path.read_bytes()
                    if mw_path.is_file() and _is_defaults_snapshot_stale(snap_bytes, mw_path.read_bytes()):
                        raw_bytes = mw_path.read_bytes()
                    else:
                        raw_bytes = snap_bytes
                elif (
                    raw_bytes is None
                    and git_status in {"untracked", "no_git"}
                    and mw_path.is_file()
                ):
                    raw_bytes = mw_path.read_bytes()
                mw = yaml.safe_load(raw_bytes.decode("utf-8")) if raw_bytes else None
                if isinstance(mw, dict):
                    raw_safety = mw.get("safety")
                    safety = raw_safety if isinstance(raw_safety, dict) else {}
                    for k in ("enabled", "stop_on_startup"):
                        if isinstance(safety.get(k), bool):
                            defaults[f"safety.{k}"] = safety[k]
                    raw_vr = mw.get("vr")
                    vr_cfg = raw_vr if isinstance(raw_vr, dict) else {}
                    vr_hz = _bounded_float(vr_cfg.get("web_pose_hz"), low=1e-6, high=60.0)
                    if vr_hz is not None:
                        defaults["vr.web_pose_hz"] = vr_hz
                    raw_ros = mw.get("ros")
                    ros_cfg = raw_ros if isinstance(raw_ros, dict) else {}
                    raw_mux = ros_cfg.get("command_mux")
                    mux_cfg = raw_mux if isinstance(raw_mux, dict) else {}
                    if isinstance(mux_cfg.get("source"), str) and mux_cfg["source"] in {"vr", "motion", "exoskeleton"}:
                        defaults["ros.command_mux.source"] = mux_cfg["source"]
                    ready_to = _bounded_float(mux_cfg.get("hardware_ready_timeout_sec"), low=0.05, high=60.0)
                    if ready_to is not None:
                        defaults["ros.command_mux.hardware_ready_timeout_sec"] = ready_to
                    raw_inter = ros_cfg.get("intervention")
                    inter = raw_inter if isinstance(raw_inter, dict) else {}
                    if inter:
                        for bkey in ("legacy_topics", "automatic_recording"):
                            if type(inter.get(bkey)) is bool:
                                defaults[f"ros.intervention.{bkey}"] = inter[bkey]
                        float_bounds = (
                            ("first_point_jump_rad", 1e-6, 6.2832),
                            ("max_target_error_rad", 1e-6, 6.2832),
                            ("max_arm_velocity_rad_s", 1e-6, 20.0),
                            ("max_arm_acceleration_rad_s2", 1e-6, 100.0),
                            ("peer_heartbeat_timeout_sec", 0.3, 5.0),
                        )
                        for fkey, low, high in float_bounds:
                            fval = _bounded_float(inter.get(fkey), low=low, high=high)
                            if fval is not None:
                                defaults[f"ros.intervention.{fkey}"] = fval
        except (OSError, UnicodeDecodeError, yaml.YAMLError):
            pass

    return {"profile_id": active_id, "defaults": defaults}


def _robot_middleware_fields(value: dict[str, Any]) -> dict[str, Any]:
    return {
        section: {key: copy.deepcopy(value[section][key]) for key in defaults}
        for section, defaults in ROBOT_MIDDLEWARE_DEFAULTS.items()
    }


def validate_robot_middleware(value: dict[str, Any]) -> dict[str, Any]:
    """Validate a portable robot configuration, excluding host settings."""
    if not isinstance(value, dict):
        raise ConfigError("robot middleware configuration must be an object")
    for section, settings in value.items():
        if section not in ROBOT_MIDDLEWARE_DEFAULTS:
            raise ConfigError(f"robot middleware cannot configure {section}")
        if not isinstance(settings, dict):
            raise ConfigError(f"robot middleware {section} must be an object")
        unknown = set(settings) - set(ROBOT_MIDDLEWARE_DEFAULTS[section])
        if unknown:
            raise ConfigError(f"robot middleware cannot configure {section}.{sorted(unknown)[0]}")
    mux = value.get("ros", {}).get("command_mux", {})
    if not isinstance(mux, dict) or set(mux) - set(DEFAULT_CONFIG["ros"]["command_mux"]):
        raise ConfigError("robot middleware ros.command_mux contains unsupported fields")
    for key, setting in value.get("safety", {}).items():
        if key != "stop_topic" and not isinstance(setting, bool):
            raise ConfigError(f"safety.{key} must be boolean")
    try:
        normalized = validate_config(_merge(ROBOT_MIDDLEWARE_DEFAULTS, value))
    except (TypeError, ValueError, OverflowError) as exc:
        raise ConfigError(str(exc)) from exc
    return _robot_middleware_fields(normalized)


def _replace_files(payloads: dict[Path, bytes | None]) -> None:
    """Stage every write before replacing/removing files; restore prior files on failure."""
    staged: dict[Path, str] = {}
    previous: dict[Path, bytes | None] = {}
    replaced: list[Path] = []
    try:
        for path, payload in payloads.items():
            previous[path] = path.read_bytes() if path.exists() else None
            if payload is None:
                continue
            path.parent.mkdir(parents=True, exist_ok=True)
            fd, name = tempfile.mkstemp(prefix=f".{path.name}.", dir=path.parent)
            staged[path] = name
            with os.fdopen(fd, "wb") as stream:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
        for path, payload in payloads.items():
            if payload is None:
                path.unlink(missing_ok=True)
            else:
                os.replace(staged[path], path)
            replaced.append(path)
    except Exception:
        for path in reversed(replaced):
            original = previous[path]
            if original is None:
                path.unlink(missing_ok=True)
            else:
                path.parent.mkdir(parents=True, exist_ok=True)
                fd, name = tempfile.mkstemp(prefix=f".{path.name}.rollback-", dir=path.parent)
                try:
                    with os.fdopen(fd, "wb") as stream:
                        stream.write(original)
                        stream.flush()
                        os.fsync(stream.fileno())
                    os.replace(name, path)
                finally:
                    if os.path.exists(name):
                        os.unlink(name)
        raise
    finally:
        for name in staged.values():
            if os.path.exists(name):
                os.unlink(name)


class ConfigStore:
    def __init__(self, path: str | Path):
        self.path = Path(path).expanduser().resolve()
        self._lock = threading.RLock()
        self.value = copy.deepcopy(DEFAULT_CONFIG)

    @staticmethod
    def _runtime_selection(value: dict[str, Any]) -> dict[str, Any]:
        validated = validate_config(value)
        # The controller, API and simulator honor these startup overrides.
        # Load camera/recording settings from that same profile as well.
        for variable, key in (("HC_ROBOT_NAME", "active"), ("HC_ROBOT_CONFIG_ROOT", "root")):
            if os.environ.get(variable):
                validated["robot_profiles"][key] = os.environ[variable]
        return validate_config(validated)

    def _profile_middleware_path(self, value: dict[str, Any]) -> Path | None:
        selection = value["robot_profiles"]
        active = selection.get("active", "")
        if not active:
            return None
        root = Path(selection["root"]).expanduser()
        if not root.is_absolute():
            root = self.path.parent / root
        return root.resolve() / active / "middleware.yaml"

    def _profile_override_path(self, value: dict[str, Any]) -> Path | None:
        from middleware.core.host_state import resolve_local_state_path, site_root
        from .robot.robot_profiles import RobotProfileError, validate_profile_id

        active = str(value.get("robot_profiles", {}).get("active") or "").strip()
        if not active:
            return None
        try:
            safe_active = validate_profile_id(active)
        except RobotProfileError:
            return None
        mw_path = self._profile_middleware_path(value)
        if mw_path is None:
            return None
        root_hash = hashlib.sha256(str(mw_path.parent.parent.resolve()).encode("utf-8")).hexdigest()[:8]
        runtime_env = os.environ.get("HC_TELEOP_RUNTIME_DIR", "").strip()
        site = site_root()
        if self.path == site / "middleware/config.yaml":
            base = site / "state"
            if mw_path.parent.parent == site / "robots":
                # Retain existing sparse overrides after moving packaged profiles.
                overrides = base / "robot_overrides"
                if not (overrides / f"{safe_active}-{root_hash}/middleware.yaml").exists():
                    for factory in (Path(__file__).resolve().parents[2], Path("/opt/hc-teleop-robotic")):
                        old = hashlib.sha256(str(factory / "adapters/robots").encode()).hexdigest()[:8]
                        if (overrides / f"{safe_active}-{old}/middleware.yaml").is_file():
                            root_hash = old
                            break
        elif runtime_env:
            base = Path(runtime_env).expanduser().resolve()
        else:
            local_state = resolve_local_state_path(self.path)
            base = local_state.parent if local_state is not None else (self.path.parent / "runtime")
        return (base / "robot_overrides" / f"{safe_active}-{root_hash}" / "middleware.yaml").resolve()

    def apply_profile(self, value: dict[str, Any]) -> dict[str, Any]:
        """Load the selected robot's settings without modifying either file."""
        validated = self._runtime_selection(value)
        path = self._profile_middleware_path(validated)
        if path is None or not path.is_file():
            return validated
        try:
            loaded_factory = yaml.safe_load(path.read_text(encoding="utf-8"))
            if loaded_factory is None:
                loaded_factory = {}
            factory_robot = validate_robot_middleware(loaded_factory)
        except (OSError, yaml.YAMLError, ValueError) as exc:
            raise ConfigError(f"unable to read robot middleware {path}: {exc}") from exc
        robot = factory_robot
        override_path = self._profile_override_path(validated)
        if _should_use_profile_override(path, override_path) and override_path is not None and override_path.is_file():
            try:
                loaded_override = yaml.safe_load(override_path.read_text(encoding="utf-8"))
                if loaded_override is None:
                    loaded_override = {}
                if not isinstance(loaded_override, dict):
                    raise ConfigError("robot middleware override must be an object")
                robot = validate_robot_middleware(_merge(factory_robot, loaded_override))
            except (OSError, yaml.YAMLError, ValueError) as exc:
                raise ConfigError(f"unable to read robot middleware {override_path}: {exc}") from exc
        # Replace each robot-owned field, including complete lists and camera
        # settings, so no settings from the previously selected robot survive.
        for section, settings in robot.items():
            if section in {"camera", "safety"}:
                validated[section] = copy.deepcopy(settings)
            else:
                validated[section].update(copy.deepcopy(settings))
        return validate_config(validated)

    def load(self) -> dict[str, Any]:
        from middleware.core.host_state import load_host_config_raw, resolve_local_state_path
        with self._lock:
            local_state = resolve_local_state_path(self.path)
            if self.path.exists() or (local_state is not None and local_state.is_file()):
                loaded = load_host_config_raw(self.path)
                self.value = self.apply_profile(loaded)
            else:
                self.value = self.apply_profile({})
                self.save(self.value)
            return copy.deepcopy(self.value)

    def update(self, mutator: Callable[[dict[str, Any]], dict[str, Any] | None]) -> dict[str, Any]:
        """Atomically read-modify-save self.value under self._lock to prevent lost concurrent updates."""
        with self._lock:
            draft = copy.deepcopy(self.value)
            result = mutator(draft)
            proposed = draft if result is None else result
            return self.save(proposed)

    def save(self, value: dict[str, Any]) -> dict[str, Any]:
        from middleware.core.host_state import compute_dict_override_diff, resolve_local_state_path
        with self._lock:
            validated = self._runtime_selection(value)
            path = self._profile_middleware_path(validated)
            previous_path = self._profile_middleware_path(self.value)
            package_exists = path is not None and path.is_file()
            switching = path != previous_path
            if switching:
                validated = self.apply_profile(validated)
            host = copy.deepcopy(validated)
            payloads: dict[Path, bytes | None] = {}
            if package_exists:
                robot = validate_robot_middleware(_robot_middleware_fields(validated))
                if not switching:
                    override_path = self._profile_override_path(validated)
                    if not _should_use_profile_override(path, override_path):
                        new_mw_bytes = yaml.safe_dump(robot, allow_unicode=True, sort_keys=False).encode("utf-8")
                        defaults_snapshot = path.parent / ".middleware.defaults.yaml"
                        git_status, _ = _probe_git_head_bytes(path)
                        if git_status in {"untracked", "no_git"}:
                            current_mw_bytes = path.read_bytes()
                            if defaults_snapshot.is_file():
                                prev_snap = defaults_snapshot.read_bytes()
                                base_factory = (
                                    current_mw_bytes
                                    if _is_defaults_snapshot_stale(prev_snap, current_mw_bytes)
                                    else prev_snap
                                )
                            else:
                                base_factory = current_mw_bytes
                            payloads[defaults_snapshot] = _stamp_defaults_snapshot(base_factory, new_mw_bytes)
                        payloads[path] = new_mw_bytes
                    else:
                        if override_path is None:
                            raise ConfigError(f"robot middleware {path} is read-only and no writable override path is available")
                        try:
                            loaded_factory = yaml.safe_load(path.read_text(encoding="utf-8"))
                            if loaded_factory is None:
                                loaded_factory = {}
                            factory_robot = validate_robot_middleware(loaded_factory)
                        except (OSError, yaml.YAMLError, ValueError) as exc:
                            raise ConfigError(f"unable to read robot middleware {path}: {exc}") from exc
                        delta = compute_dict_override_diff(factory_robot, robot)
                        if delta:
                            payloads[override_path] = yaml.safe_dump(
                                delta, allow_unicode=True, sort_keys=False
                            ).encode("utf-8")
                        elif override_path.is_file():
                            payloads[override_path] = None
                for section, defaults in ROBOT_MIDDLEWARE_DEFAULTS.items():
                    for key in defaults:
                        host[section].pop(key, None)
            local_state = resolve_local_state_path(self.path)
            if local_state is not None and self.path.is_file():
                base_raw = yaml.safe_load(self.path.read_text(encoding="utf-8")) or {}
                base_host = copy.deepcopy(self._runtime_selection(base_raw))
                if package_exists:
                    for section, defaults in ROBOT_MIDDLEWARE_DEFAULTS.items():
                        for key in defaults:
                            base_host[section].pop(key, None)
                delta = compute_dict_override_diff(base_host, host)
                header = (
                    "# 本机运行期状态覆盖文件（由网页控制台自动维护，不纳入 Git 跟踪）。\n"
                    "# 仓库默认主机模板见 middleware/config.yaml；机型专属相机/话题配置见 adapters/robots/<active>/middleware.yaml。\n"
                )
                body = yaml.safe_dump(delta, allow_unicode=True, sort_keys=False) if delta else "{}\n"
                payloads[local_state] = (header + body).encode("utf-8")
            else:
                payloads[self.path] = yaml.safe_dump(host, allow_unicode=True, sort_keys=False).encode("utf-8")
            _replace_files(payloads)
            self.value = validated
            return copy.deepcopy(validated)
