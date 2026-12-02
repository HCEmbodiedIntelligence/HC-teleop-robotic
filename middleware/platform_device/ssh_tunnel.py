"""Optional OpenSSH transport for the device API. All published paths are read-only."""

import asyncio
import logging
import os
from pathlib import Path
import re
import shlex
import stat
import subprocess
import sys
import tempfile
from contextlib import asynccontextmanager, suppress

LOG = logging.getLogger("platform-device")
_SUPERVISOR = Path(__file__).resolve().parents[2] / "tools/runtime/process_supervisor.py"
_CHECK_SECONDS = 1
_OPTIONS = (
    "BatchMode=yes", "StrictHostKeyChecking=yes", "UpdateHostKeys=no",
    "ExitOnForwardFailure=yes", "StreamLocalBindUnlink=no", "StreamLocalBindMask=0177",
    "ConnectTimeout=5", "ServerAliveInterval=10", "ServerAliveCountMax=2",
    "ConnectionAttempts=1", "ControlMaster=no", "ControlPath=none", "ControlPersist=no",
    "ForkAfterAuthentication=no", "PermitLocalCommand=no", "ProxyCommand=none",
    "KnownHostsCommand=none", "ForwardAgent=no", "ForwardX11=no", "Tunnel=no",
    "CanonicalizeHostname=no", "ClearAllForwardings=no",
)


def validate_ssh_binding(cfg):
    if "api_ssh_host" not in cfg:
        if "api_ssh_config" in cfg:
            raise ValueError("api_ssh_config requires api_ssh_host")
        return
    alias = cfg["api_ssh_host"]
    if not isinstance(alias, str) or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,126}", alias):
        raise ValueError("api_ssh_host must be a local OpenSSH Host alias")
    for key in ("api_unix_socket", "api_ssh_config"):
        if key == "api_ssh_config" and key not in cfg:
            continue
        path = cfg.get(key)
        if not isinstance(path, str) or not Path(path).is_absolute() or any(ord(c) < 32 for c in path):
            raise ValueError(f"{key} must be an absolute path")


def _listening(path):
    """Check the Linux listener table without sending empty requests through SSH."""
    try:
        target = path.resolve(strict=True)
        if not stat.S_ISSOCK(target.stat().st_mode):
            return False
        with open("/proc/net/unix") as table:
            for entry in table:
                parts = entry.rstrip("\n").split(maxsplit=7)
                if (len(parts) == 8 and parts[3:6] == ["00010000", "0001", "01"]
                        and parts[7] in (str(path), str(target))):
                    return True
    except (OSError, RuntimeError):
        pass
    return False


def _ssh_command(cfg, workdir):
    """Snapshot one declarative config and redirect its local bind into our private directory."""
    source = Path(cfg.get("api_ssh_config", Path.home() / ".ssh/config"))
    with source.open() as profile:
        st = os.fstat(profile.fileno())
        if not stat.S_ISREG(st.st_mode) or st.st_uid not in (0, os.getuid()) or st.st_mode & 0o022:
            raise ValueError("SSH config must be an account-owned or root-owned protected file")
        lines = profile.readlines()
    private_socket = workdir / "api.sock"
    config = workdir / "ssh.conf"
    with open(config, "x", opener=lambda p, f: os.open(p, f, 0o600)) as out:
        for line in lines:
            directive = re.match(r"^\s*([A-Za-z][A-Za-z0-9]*)[\s=]+(.*)$", line)
            if directive:
                key, value = directive[1].lower(), directive[2].lstrip("= \t")
                if key in {"include", "match", "proxycommand", "proxyjump", "localcommand",
                           "remotecommand", "knownhostscommand", "pkcs11provider", "securitykeyprovider"}:
                    raise ValueError("use a dedicated declarative SSH config without command hooks or includes")
                if key == "localforward":
                    fields = shlex.split(value, comments=True)
                    if len(fields) == 2 and fields[0] == cfg["api_unix_socket"]:
                        if not re.fullmatch(r"(?:[A-Za-z0-9_.-]+|\[[0-9A-Fa-f:.]+\]):[0-9]{1,5}", fields[1]):
                            raise ValueError("device LocalForward requires a fixed remote TCP endpoint")
                        line = f"    LocalForward {private_socket} {fields[1]}\n"
            out.write(line)
    cmd = ["ssh", "-N", "-T", "-F", str(config)]
    for option in _OPTIONS:
        cmd.extend(("-o", option))
    cmd.append(cfg["api_ssh_host"])
    effective = subprocess.run(
        [cmd[0], "-G", *cmd[1:]], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL, timeout=4, text=True, check=False,
    )
    forwards = [line.split(maxsplit=2) for line in effective.stdout.splitlines()
                if line.startswith(("localforward ", "dynamicforward ", "remoteforward "))]
    if (effective.returncode or len(forwards) != 1 or len(forwards[0]) != 3
            or forwards[0][:2] != ["localforward", str(private_socket)]):
        raise ValueError("the selected SSH alias must bind exactly one LocalForward matching api_unix_socket")
    return [sys.executable, str(_SUPERVISOR), "--parent", str(os.getpid()), "--grace", "2", "--", *cmd]


def _route(link, target):
    # Both names modified here are inside our own mkdtemp(0700).
    tmp = link.with_suffix(".next")
    tmp.symlink_to(target)
    os.replace(tmp, link)


def _spawn_forward(command):
    return subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, start_new_session=True)


async def _own_connection(cfg, link, external):
    with tempfile.TemporaryDirectory(dir=link.parent) as temp:
        workdir = Path(temp)
        command = await asyncio.to_thread(_ssh_command, cfg, workdir)
        if _listening(external):
            return
        proc = _spawn_forward(command)
        try:
            published = False
            while proc.poll() is None:
                if _listening(external):
                    LOG.info("device API reusing external SSH socket")
                    return
                if not published and _listening(workdir / "api.sock"):
                    _route(link, workdir / "api.sock")
                    LOG.info("device API SSH forward ready")
                    published = True
                await asyncio.sleep(_CHECK_SECONDS)
            raise RuntimeError(f"SSH forward exited with status {proc.returncode}")
        finally:
            _route(link, external)
            if proc.poll() is None:
                proc.terminate()
            await asyncio.to_thread(proc.wait)


async def _monitor(cfg, link, external):
    delay = 1
    while True:
        if _listening(external):
            delay = 1
            await asyncio.sleep(_CHECK_SECONDS)
            continue
        try:
            await _own_connection(cfg, link, external)
            delay = 1
        except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as exc:
            LOG.warning("device API tunnel unavailable (%s), retry in %ss", exc, delay)
            await asyncio.sleep(delay)
            delay = min(delay * 2, 15)


@asynccontextmanager
async def device_api_socket(cfg):
    validate_ssh_binding(cfg)
    if "api_ssh_host" not in cfg:
        yield cfg.get("api_unix_socket")
        return
    external = Path(cfg["api_unix_socket"])
    with tempfile.TemporaryDirectory(prefix="hc-device-api-", dir="/tmp") as temp:
        link = Path(temp) / "route.sock"
        _route(link, external)
        if _listening(external):
            LOG.info("device API reusing external SSH socket")
        monitor = asyncio.create_task(_monitor(cfg, link, external))
        try:
            yield str(link)
        finally:
            monitor.cancel()
            with suppress(asyncio.CancelledError):
                await monitor
