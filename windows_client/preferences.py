"""Current user's last successful workstation connection choice."""

import ipaddress
import json
import os
from pathlib import Path
import tempfile

from windows_client.bridge import DEFAULT_SITE, site_origin


def preferences_path():
    root = os.environ.get("LOCALAPPDATA")
    return Path(root) / "HC-Teleop" / "connection.json" if root else None


def connection_defaults(config):
    defaults = ("lan" if config else "platform", (config or {}).get("headset", ""), DEFAULT_SITE)
    path = preferences_path()
    if path is None:
        return defaults
    try:
        profile = json.loads(path.read_text(encoding="utf-8-sig"))
        mode, headset, site = profile["mode"], profile["headset"], profile["site"]
        if mode not in ("platform", "lan") or not isinstance(site, str):
            return defaults
        site_origin(site)
        headset = str(ipaddress.IPv4Address(headset))
        return ("platform" if mode == "lan" and not config else mode), headset, site
    except (KeyError, ValueError, OSError, TypeError):
        return defaults


def save_connection(mode, headset, site):
    path = preferences_path()
    if path is None:
        return
    site_origin(site)
    profile = {"mode": mode, "headset": str(ipaddress.IPv4Address(headset)), "site": site}
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, name = tempfile.mkstemp(dir=path.parent, prefix="connection-", suffix=".tmp")
    temporary = Path(name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            json.dump(profile, f, ensure_ascii=False)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)
