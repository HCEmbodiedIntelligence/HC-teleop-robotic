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
from middleware.core.platform_connection import local_robot
from middleware.platform_sessions import check_device_socket, device_api_tls, platform_url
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


async def enroll(cfg, local, link):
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
        if not attempt.exists():
            atomic_json(attempt, {"request_id": uuid4().hex, "local_robot": local})
        pending = read_json(attempt)
        if pending["local_robot"] != local:
            raise ValueError("robot profile changed since this enrollment attempt")
        async with aiohttp.ClientSession(
            connector=aiohttp.UnixConnector(path=sock) if sock else None,
            timeout=aiohttp.ClientTimeout(total=10),
        ) as http:
            async with http.post(
                base + "/api/v1/robot-ingest/connections:redeem",
                json={**pending, "ticket": ticket}, allow_redirects=False, ssl=tls,
            ) as response:
                if response.status != 200:
                    raise ValueError(f"platform rejected enrollment (HTTP {response.status})")
                result = await response.json()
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
            os.replace(stage, target)
            os.fsync(directory_fd)
        finally:
            Path(stage).unlink(missing_ok=True)
        return result["robot_id"]
    finally:
        os.close(directory_fd)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--middleware-config", default=str(Path(__file__).resolve().parents[1] / "config.yaml"))
    args = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error("enrollment requires an interactive terminal")
    try:
        cfg = settings(args.config)
        store = ConfigStore(args.middleware_config)
        profile = local_robot(store.load(), store.path.parent)
        with warnings.catch_warnings():
            warnings.simplefilter("error", getpass.GetPassWarning)
            link = getpass.getpass("粘贴平台接入详情中的一次性连接链接（输入隐藏），然后回车：")
        robot_id = asyncio.run(enroll(cfg, profile, link))
        print(f"已绑定机器人 {robot_id}。可以启动设备心跳。")
    except (ValueError, OSError, UploadError, aiohttp.ClientError, EOFError, getpass.GetPassWarning) as exc:
        # Network responses and clipboard contents may contain credentials.
        parser.exit(1, f"Enrollment failed: {exc}\n" if isinstance(exc, ValueError)
                    else f"Enrollment failed ({type(exc).__name__}).\n")


if __name__ == "__main__":
    main()
