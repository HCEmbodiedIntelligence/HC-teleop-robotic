"""Bind this device by pasting a one-time platform link at a hidden terminal prompt."""

import argparse
import asyncio
import fcntl
import getpass
import hashlib
import os
from pathlib import Path
import sys
import tempfile
import warnings
from urllib.parse import parse_qs, urlsplit
from uuid import uuid4

import aiohttp
from humanoid_upload.common import UploadError, atomic_json, read_json
from middleware.core.config import ConfigStore
from middleware.core.robot.robot_profiles import validate_profile_id
from middleware.core.uploads.platform_connection import local_robot
from middleware.platform_sessions import api_json_session, check_device_socket, device_api_tls, platform_url
from .agent import settings


def connection_ticket(link, expected):
    if len(link) > 4096:
        raise ValueError("invalid connection link")
    location, _, fragment = link.strip().partition("#")
    # Only the configured platform receives this ticket. Never follow a URL
    # from the clipboard to redeem a credential.
    if location.rstrip("/") != expected or urlsplit(location).query:
        raise ValueError("connection link does not match the configured enrollment origin")
    params = parse_qs(fragment)
    values = params.get("robot-connect", [])
    if set(params) != {"robot-connect"} or len(values) != 1 or not 32 <= len(values[0]) <= 256:
        raise ValueError("invalid connection link")
    return values[0]


async def enroll(cfg, local, link, *, config_path=None):
    base = platform_url(cfg["base_url"])
    sock = cfg.get("api_unix_socket")
    check_device_socket(base, sock)
    tls = device_api_tls(base, cfg.get("api_ca_file"))
    expected = platform_url(cfg.get("enrollment_origin", base))
    ticket = connection_ticket(link, expected)
    target = Path(cfg.get("token_file", "")).expanduser()
    if not target.is_absolute() or target.is_symlink():
        raise ValueError("configure an absolute token_file in a private device directory")
    target.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    st = target.parent.stat()
    if st.st_mode & 0o077 or st.st_uid != os.getuid():
        raise ValueError("token_file directory must be private and owned by the device account")
    # Stable, unguessable request ID for recovery after a dropped response.
    # Keep the ticket itself strictly in memory.
    fingerprint = hashlib.sha256((expected + "#" + ticket).encode()).hexdigest()
    attempt = target.parent / (".enroll-" + fingerprint)
    directory_fd = os.open(target.parent, os.O_DIRECTORY | os.O_RDONLY)
    try:
        fcntl.flock(directory_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        original = None
        if config_path is not None:
            config_path = Path(config_path).expanduser().resolve(strict=True)
            original = read_json(config_path)
            if (not isinstance(original, dict) or config_path == target
                    or original.get("token_file") != cfg.get("token_file")
                    or platform_url(original["base_url"]) != base):
                raise ValueError("device configuration changed; reload it before enrollment")
            profile = local.get("profile_id")
            if not isinstance(profile, str) or validate_profile_id(profile) != profile:
                raise ValueError("enrollment requires the selected local profile ID")
        if not attempt.exists():
            atomic_json(attempt, {"request_id": uuid4().hex, "local_robot": local})
        pending = read_json(attempt)
        if pending["local_robot"] != local:
            raise ValueError("robot profile changed since this enrollment attempt")
        async with api_json_session(base, sock, tls, timeout=10) as request:
            status, result = await request("POST", "/api/v1/robot-ingest/connections:redeem",
                                           body={**pending, "ticket": ticket})
            if status != 200:
                raise ValueError(f"platform rejected enrollment (HTTP {status})")
        token = result.get("token")
        if (not isinstance(token, str) or not token.startswith("hcri_")
                or result.get("local_robot") != local or not result.get("robot_id")):
            raise ValueError("platform enrollment returned an invalid device identity")
        fd, stage = tempfile.mkstemp(dir=target.parent)
        try:
            with os.fdopen(fd, "w") as out:
                out.write(token)
                out.flush()
                os.fsync(out.fileno())
            previous = attempt.with_suffix(".previous-token")
            if original is not None:
                if read_json(config_path) != original:
                    raise ValueError("device configuration changed during enrollment; retry")
                if original.get("robot_profile") != profile:
                    # A stopped update must never pair the previous device credential
                    # with the newly confirmed robot profile. The same link can retry.
                    if target.exists():
                        os.replace(target, previous)
                        os.fsync(directory_fd)
                    try:
                        atomic_json(config_path, {**original, "robot_profile": profile})
                    except OSError:
                        if previous.exists() and read_json(config_path) == original:
                            os.replace(previous, target)
                            os.fsync(directory_fd)
                        raise
            os.replace(stage, target)
            os.fsync(directory_fd)
            if original is not None:
                previous.unlink(missing_ok=True)
        finally:
            Path(stage).unlink(missing_ok=True)
        return result["robot_id"]
    finally:
        os.close(directory_fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    from middleware.core.host_state import default_config_path, site_root
    site = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "hc-platform-teleop/live.json"
    central = site_root() / "state/live.json"
    if central.is_file():
        site = central
    parser.add_argument("--config", default=os.environ.get("HC_TELEOP_DEVICE_CONFIG") or site)
    parser.add_argument("--middleware-config", default=os.environ.get("HC_MIDDLEWARE_CONFIG"))
    args = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error("enrollment requires an interactive terminal")
    try:
        cfg = settings(args.config)
        store = ConfigStore(args.middleware_config or default_config_path())
        middleware = store.load()
        if not args.middleware_config and not os.environ.get("HC_ROBOT_NAME") and cfg.get("robot_profile"):
            middleware["robot_profiles"]["active"] = validate_profile_id(cfg["robot_profile"])
        profile = local_robot(middleware, store.path.parent)
        print(f"本次绑定的本机机器人配置为 {profile['profile_id']}。")
        with warnings.catch_warnings():
            warnings.simplefilter("error", getpass.GetPassWarning)
            link = getpass.getpass("粘贴平台接入详情中的一次性连接链接（输入隐藏），然后回车：")
        robot_id = asyncio.run(enroll(cfg, profile, link, config_path=args.config))
        print(f"已绑定机器人 {robot_id}。可以启动设备心跳。")
    except (ValueError, OSError, asyncio.TimeoutError, UploadError, aiohttp.ClientError, EOFError, getpass.GetPassWarning) as exc:
        # Network responses and clipboard contents may contain credentials.
        parser.exit(1, f"Enrollment failed: {exc}\n" if isinstance(exc, ValueError)
                    else f"Enrollment failed ({type(exc).__name__}).\n")


if __name__ == "__main__":
    main()
