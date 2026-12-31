#!/usr/bin/python3 -I
"""Install and launch the service as its configured user. No shell evaluation."""

from __future__ import annotations

import difflib
import hashlib
import json
import os
from pathlib import Path
import pwd
import re
import shlex
import shutil
import stat
import subprocess
import sys
import tempfile

PACKAGE = Path(__file__).resolve().parent
PREFIX = PACKAGE.parents[1]
RUNTIME = Path("/var/lib/hc-teleop-robotic")
SYSTEM = Path("/etc/systemd/system")
MANAGED = Path("/var/lib/hc-teleop-units/installed.json")
UNITS = (
    "hc-teleop.service", "hc-teleop.service.d/10-hc-rt-limits.conf",
    "hc-rt.slice", "hc-support.slice", "hc-media.slice", "hc-background.slice",
)


def service_identity() -> tuple[pwd.struct_passwd, Path]:
    settings = json.loads((PACKAGE / "service.json").read_text())
    try:
        user = pwd.getpwnam(settings["user"])
    except KeyError:
        raise SystemExit(f"Service user {settings['user']} not found. Create the account and run dpkg --configure hc-teleop-robotic.")
    home = Path(settings["home"] or user.pw_dir)
    if not user.pw_uid or not home.is_absolute() or home in (Path("/"), Path("/root")):
        raise SystemExit(f"Refusing privileged or invalid service home for {user.pw_name}: {home}")
    return user, home


def become_user(user: pwd.struct_passwd, home: Path) -> None:
    if os.geteuid() == 0:
        os.setgroups([])
        os.setgid(user.pw_gid)
        os.setuid(user.pw_uid)
    if os.geteuid() != user.pw_uid or not home.is_dir():
        raise SystemExit(f"Expected {user.pw_name} with an accessible home directory {home}")
    os.environ.update(HOME=str(home), USER=user.pw_name, LOGNAME=user.pw_name)
    os.umask(0o077)


def read_environment(text: str) -> dict[str, str]:
    """EnvironmentFile-style scalar assignments, quoting and line continuation."""
    values = {}
    pending = ""
    for lineno, line in enumerate(text.splitlines(), 1):
        if not pending and (not line.strip() or line.lstrip().startswith(("#", ";"))):
            continue
        if line.endswith("\\") and not line.endswith("\\\\"):
            pending += line[:-1]
            continue
        name, sep, value = (pending + line).partition("=")
        pending = ""
        name = name.strip()
        if not sep or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name):
            raise ValueError(f"invalid assignment at line {lineno}")
        if name in {"BASH_ENV", "ENV", "SHELLOPTS", "BASHOPTS", "PATH", "HOME", "PYTHONHOME"} or name.startswith("LD_"):
            raise ValueError(f"unsafe environment variable {name} at line {lineno}")
        parser = shlex.shlex(value.strip(), posix=True)
        parser.whitespace = parser.commenters = ""
        parser.whitespace_split = True
        try:
            values[name] = "".join(parser)
        except ValueError as exc:
            raise ValueError(f"invalid quoting at line {lineno}") from exc
    if pending:
        raise ValueError("incomplete line continuation at end of file")
    return values


def write_file(dest: Path, content: bytes, mode: int = 0o600) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=dest.parent, delete=False) as tmp:
        try:
            tmp.write(content)
            tmp.flush()
            os.fchmod(tmp.fileno(), mode)
            os.replace(tmp.name, dest)
        finally:
            Path(tmp.name).unlink(missing_ok=True)


def migrate_dds_path(text: str, site: Path) -> str:
    """Relocate known DDS defaults without rewriting unrelated keys or comments."""
    defaults = {
        "/etc/hc-robot/shm_profile.xml",
        "/opt/hc-teleop-robotic/tools/runtime/shm_profile.default.xml",
        str(PREFIX / "tools/runtime/shm_profile.default.xml"),
        str(site.parent / "shm_profile.xml"),
    }

    def replace(match: re.Match[str]) -> str:
        value = match.group(2).strip()
        if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
            value = value[1:-1]
        if value not in defaults:
            return match.group(0)
        return match.group(1) + shlex.quote(str(site / "shm_profile.xml"))

    return re.sub(r"(?m)^([ \t]*FASTRTPS_DEFAULT_PROFILES_FILE[ \t]*=[ \t]*)([^\r\n]*)", replace, text)


def migrate_state(runtime: Path, state: Path) -> None:
    for name in ("local_state.yaml", "robot_overrides"):
        src, dest = runtime / name, state / name
        if src.is_symlink():
            if dest.is_symlink() or os.readlink(src) != str(dest):
                raise SystemExit(f"Review custom state link {src} before migration")
            continue
        if dest.is_symlink():
            # A preseeded site can still use the old Web UI's live state. Accept
            # only its exact link, never an indirect alias, dangling link or loop.
            if name != "local_state.yaml" or os.readlink(dest) != str(src) or not src.is_file():
                raise SystemExit(f"Review custom state link {dest} before migration")
            info = src.lstat()
            if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.geteuid()
                    or info.st_nlink != 1 or info.st_mode & 0o002):
                raise SystemExit(f"Unsafe source for state link {dest}: {src}")
            with tempfile.TemporaryDirectory(dir=runtime) as tmp:
                reverse = Path(tmp) / name
                reverse.symlink_to(dest)
                # Replace the forward link with a real file before publishing
                # the backlink. This also works across separate /home and /var.
                write_file(dest, src.read_bytes())
                reverse.replace(src)
            continue
        if not src.exists():
            continue
        if dest.exists():
            raise SystemExit(f"Two state locations exist, reconcile first: {src} and {dest}")
        shutil.move(str(src), str(dest))
        src.symlink_to(dest)


def configure_site(site: Path, legacy: bytes | None, runtime: Path) -> None:
    """Run entirely as the service user, also when invoked by dpkg."""
    site.mkdir(mode=0o700, exist_ok=True)
    if site.is_symlink() or site.stat().st_uid != os.geteuid():
        raise SystemExit(f"Expected a directory owned by the service user: {site}")
    site.chmod(0o700)
    state = site / "state"
    state.mkdir(mode=0o700, exist_ok=True)
    if state.is_symlink():
        raise SystemExit(f"Refusing state symlink {state}")
    state.chmod(0o700)
    manifest = site / ".factory-sha256.json"
    previous = json.loads(manifest.read_text()) if manifest.is_file() else {}
    current = {}

    def install(name: str, factory: bytes, migrated: bytes | None = None) -> None:
        path = site / name
        if path.is_symlink():
            raise SystemExit(f"Review site configuration symlink {path}")
        current[name] = hashlib.sha256(factory).hexdigest()
        if path.exists():
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest == current[name] or digest != previous.get(name):
                return
        write_file(path, factory if migrated is None else migrated)

    env = (PACKAGE / "systemd/hc-teleop.default").read_text().replace("@CONFIG_DIR@", str(site))
    install("hc-teleop", env.encode(), legacy)
    (site / "hc-teleop").chmod(0o600)
    host = (PREFIX / "middleware/config.yaml").read_text().replace("root: ../adapters/robots", "root: ../robots")
    install("middleware/config.yaml", host.encode())
    install("sensors.yaml", (PREFIX / "middleware/sensors.yaml").read_bytes())
    for src in sorted((PREFIX / "adapters/robots").rglob("*")):
        if src.is_file():
            install(str(src.relative_to(PREFIX / "adapters")), src.read_bytes())
    for name, default, old in (
        ("cpu_topology.env", "cpu_topology.env", site.parent / ".config/hc-robot/cpu_topology.env"),
        ("shm_profile.xml", "shm_profile.default.xml", site.parent / "shm_profile.xml"),
    ):
        shared = Path("/etc/hc-robot") / name
        src = shared if shared.is_file() else old
        imported = src.read_bytes() if not (site / name).exists() and src.is_file() else None
        install(name, (PREFIX / "tools/runtime" / default).read_bytes(), imported)

    # Render on the target CPU topology. Only a reviewed snapshot can leave the home.
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(
            [str(PREFIX / "tools/runtime/systemd/install_slices.sh"), "--render-dir", tmp,
             "--service-unit", "hc-teleop.service"], check=True,
            env={**os.environ, "HC_TELEOP_CONFIG_DIR": str(site)},
        )
        for name in UNITS:
            factory = PACKAGE / "systemd" / name if name.endswith(".service") else Path(tmp) / name
            active = Path("/etc/systemd/system") / name
            imported = active.read_bytes() if active.is_file() and not (site / "systemd" / name).exists() else None
            install("systemd/" + name, factory.read_bytes(), imported)
    env_path = site / "hc-teleop"
    original = env_path.read_bytes().decode()
    migrated = migrate_dds_path(original, site)
    if migrated != original:
        write_file(env_path, migrated.encode())
    try:
        settings = read_environment(migrated)
    except ValueError as exc:
        raise SystemExit(f"Cannot load {site / 'hc-teleop'}: {exc}")
    runtime = Path(settings.get("HC_TELEOP_RUNTIME_DIR") or runtime).expanduser()
    if not runtime.is_absolute():
        raise SystemExit(f"Expected absolute HC_TELEOP_RUNTIME_DIR in {site / 'hc-teleop'}")
    if runtime.resolve() != state.resolve():
        migrate_state(runtime, state)
    link = site / "local_state.yaml"
    if link.is_file() and not link.is_symlink() and not (state / link.name).exists():
        link.rename(state / link.name)
    if not (state / link.name).exists():
        write_file(state / link.name, b"{}\n")
    if not link.is_symlink() and not link.exists():
        link.symlink_to("state/local_state.yaml")
    elif not link.is_symlink() or os.readlink(link) != "state/local_state.yaml":
        raise SystemExit(f"Reconcile {link} with {state / 'local_state.yaml'}")
    write_file(manifest, json.dumps(current, sort_keys=True, indent=2).encode())
    print(f"HC Teleop site configuration: {site}")


def configure(user: pwd.struct_passwd, home: Path) -> None:
    legacy = None
    for path in (Path("/etc/default/hc-teleop.dpkg-backup"), Path("/etc/default/hc-teleop")):
        if path.exists():
            st = path.lstat()
            if not stat.S_ISREG(st.st_mode) or st.st_uid or st.st_mode & 0o022:
                raise SystemExit(f"Unsafe legacy environment {path}")
            legacy = path.read_bytes()
            break
    RUNTIME.mkdir(mode=0o755, exist_ok=True)
    if not stat.S_ISDIR(RUNTIME.lstat().st_mode):
        raise SystemExit(f"Refusing non-directory {RUNTIME}")
    os.chown(RUNTIME, user.pw_uid, user.pw_gid)
    become_user(user, home)
    configure_site(home / "HC-teleop-config", legacy, RUNTIME)


def launch(site: Path, cli_args: list[str] | None = None) -> None:
    env_path = site / "hc-teleop"
    try:
        values = read_environment(env_path.read_text())
    except (OSError, ValueError) as exc:
        raise SystemExit(f"Cannot load {env_path}: {exc}")
    if cli_args is None:
        os.environ.update(values)
    else:
        for name, value in values.items():
            os.environ.setdefault(name, value)
    os.environ.setdefault("HC_RECORDING_READINESS", "1")
    os.environ.setdefault("HC_STARTUP_STABLE_SEC", "10")
    os.environ.setdefault("HC_CONTROL_START_DISABLED", "1")
    os.environ["HC_TELEOP_CONFIG_DIR"] = str(site)
    os.environ["HC_SITE_ENV_LOADED"] = "1"
    run = str(PREFIX / "run.sh")
    os.execv(run, [run, *(cli_args if cli_args is not None else ["teleop"])])


def snapshot(site: Path) -> dict[str, str]:
    result = {}
    for name in UNITS:
        src = site / "systemd" / name
        if not stat.S_ISREG(src.lstat().st_mode) or src.stat().st_size > 65536:
            raise SystemExit(f"Expected a regular unit of at most 64 KiB: {src}")
        text = src.read_text()
        if not text.strip() or any(not c.isprintable() and c not in "\n\t" for c in text):
            raise SystemExit(f"Empty unit or unexpected control characters: {src}")
        result[name] = text
    return result


def reviewed_changes(units: dict[str, str], system: Path, vendor: Path) -> tuple[dict[Path, str], str]:
    digest = hashlib.sha256()
    changes = {}
    for name in UNITS:
        target = system / name
        if target.is_symlink() or target.parent.is_symlink():
            raise SystemExit(f"Refusing to replace a system symlink: {target}")
        active = target if target.exists() else vendor / name
        before = active.read_text() if active.is_file() else ""
        after = units[name]
        digest.update(json.dumps([name, before, after]).encode())
        if before != after:
            changes[target] = after
            print("".join(difflib.unified_diff(before.splitlines(True), after.splitlines(True),
                                               fromfile=str(active), tofile=f"site/{name}")))
    return changes, digest.hexdigest()


def remove_managed() -> None:
    """Remove only reviewed files we created and which root hasn't changed."""
    if not MANAGED.is_file():
        return
    installed = json.loads(MANAGED.read_text())
    for name in UNITS:
        target = SYSTEM / name
        if name not in installed or target.is_symlink() or target.parent.is_symlink() or not target.is_file():
            continue
        if hashlib.sha256(target.read_bytes()).hexdigest() == installed[name]:
            target.unlink()
    MANAGED.unlink()


def manage_units(token: str | None) -> None:
    if os.geteuid() != 0:
        raise SystemExit("Use sudo hc-teleop-units review before applying any unit changes.")
    # Snapshot in a process which irrevocably drops privileges before touching
    # the home directory. Never open a user-controlled path as root.
    data = subprocess.check_output([sys.executable, "-I", "-B", str(Path(__file__).resolve()), "snapshot"], timeout=15)
    changes, digest = reviewed_changes(json.loads(data), SYSTEM, Path("/lib/systemd/system"))
    if not changes:
        print("No pending unit changes.")
        return
    if token is None:
        print(f"After reviewing the entire diff: sudo hc-teleop-units apply {digest}")
        return
    if token != digest:
        raise SystemExit("Snapshot changed or digest does not match. Review again.")
    installed = json.loads(MANAGED.read_text()) if MANAGED.is_file() else {}
    for path, text in changes.items():
        name = str(path.relative_to(SYSTEM))
        if not path.exists() or name in installed:
            installed[name] = hashlib.sha256(text.encode()).hexdigest()
        write_file(path, text.encode(), 0o644)
    write_file(MANAGED, json.dumps(installed, sort_keys=True).encode())
    if Path("/run/systemd/system").is_dir():
        subprocess.run(["/usr/bin/systemctl", "daemon-reload"], check=True)
    print("Installed reviewed unit files. No service was started or restarted.")


def main(argv: list[str]) -> None:
    if argv[:1] == ["cli"]:
        if os.geteuid() == 0:
            raise SystemExit("Run the site launcher as the service user, without sudo.")
        site = Path(os.environ.get("HC_TELEOP_CONFIG_DIR") or Path.home() / "HC-teleop-config")
        launch(site.expanduser().absolute(), cli_args=argv[1:])
        return
    if argv == ["remove-managed"] and os.geteuid() == 0:
        remove_managed()
        return
    if argv == ["review"] or len(argv) == 2 and argv[0] == "apply":
        manage_units(argv[1] if len(argv) == 2 else None)
        return
    if argv not in (["launch"], ["configure"], ["snapshot"]):
        raise SystemExit("Usage: sudo hc-teleop-units review | sudo hc-teleop-units apply SHA256")
    user, home = service_identity()
    if argv == ["configure"]:
        configure(user, home)
        return
    become_user(user, home)
    site = home / "HC-teleop-config"
    if argv == ["snapshot"]:
        print(json.dumps(snapshot(site)))
    else:
        launch(site)


if __name__ == "__main__":
    main(sys.argv[1:])
