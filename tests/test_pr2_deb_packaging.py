"""Regression tests for .deb packaging, PACKAGE_MANIFEST verification, and read-only runtime paths."""
from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import stat
import subprocess
import sys

import pytest

from middleware.core import host_state
from middleware.core.config import ConfigStore
from middleware.core.recording.recording_artifacts import RecordingArtifacts
from middleware.core.recording.topic_recorder import TopicRecorder
from tools.runtime import verify_checkout
from tools.packaging import site_config


REPO_ROOT = Path(__file__).resolve().parents[1]


def test_resolve_runtime_path_remaps_repo_runtime_defaults(monkeypatch, tmp_path):
    custom_rt = (tmp_path / "var_lib_runtime").resolve()
    monkeypatch.setenv("HC_TELEOP_RUNTIME_DIR", str(custom_rt))

    mw_dir = REPO_ROOT / "middleware"
    assert host_state.resolve_runtime_root() == custom_rt
    assert host_state.resolve_runtime_path("../runtime/topic_recordings", mw_dir) == (
        custom_rt / "topic_recordings"
    )
    assert host_state.resolve_runtime_path("runtime/topic_recordings", mw_dir) == (
        custom_rt / "topic_recordings"
    )
    assert host_state.resolve_runtime_path("../runtime/artifact_state", mw_dir) == (
        custom_rt / "artifact_state"
    )
    assert host_state.resolve_runtime_path("../runtime/upload_queue", mw_dir) == (
        custom_rt / "upload_queue"
    )
    # Explicit absolute path is preserved untouched
    abs_dir = (tmp_path / "external_data").resolve()
    assert host_state.resolve_runtime_path(str(abs_dir), mw_dir) == abs_dir
    # Relative path outside repo runtime (e.g. pytest tmp_path) is not hijacked
    assert host_state.resolve_runtime_path("recordings", tmp_path) == (tmp_path / "recordings").resolve()


def test_topic_recorder_and_artifacts_use_hc_teleop_runtime_dir(monkeypatch, tmp_path):
    custom_rt = (tmp_path / "deb_runtime").resolve()
    monkeypatch.setenv("HC_TELEOP_RUNTIME_DIR", str(custom_rt))
    mw_dir = REPO_ROOT / "middleware"

    recorder = TopicRecorder({"directory": "../runtime/topic_recordings"}, mw_dir)
    assert recorder.directory == custom_rt / "topic_recordings"
    assert recorder.artifact_state_dir == custom_rt / "artifact_state"

    artifacts = RecordingArtifacts(
        {
            "artifact_state_dir": "../runtime/artifact_state",
            "upload_job_state_dir": "../runtime/recording_uploads",
        },
        mw_dir,
        recorder.directory,
    )
    assert artifacts.state_dir == custom_rt / "artifact_state"
    assert artifacts.job_dir == custom_rt / "recording_uploads"


def test_verify_checkout_accepts_valid_package_manifest_without_git(tmp_path):
    pkg_root = tmp_path / "opt_hc_teleop"
    pkg_root.mkdir()
    artifact = pkg_root / "adapters/v23/cpp/build/controller_v2_3_ros2_cpp"
    artifact.parent.mkdir(parents=True)
    artifact.write_bytes(b"ELF")
    manifest = {
        "schema_version": "hc-teleop-package-manifest/v1",
        "package": "hc-teleop-robotic",
        "package_version": "2.0.0+test",
        "main_commit": "0123456789abcdef0123456789abcdef01234567",
        "motion_server_commit": "fedcba9876543210fedcba9876543210fedcba98",
        "required_artifacts": ["adapters/v23/cpp/build/controller_v2_3_ros2_cpp"],
    }
    (pkg_root / "PACKAGE_MANIFEST.json").write_text(json.dumps(manifest), encoding="utf-8")

    res = verify_checkout.verify_checkout(pkg_root)
    assert res["source"] == "package_manifest"
    assert res["main_commit"] == manifest["main_commit"]
    assert res["motion_server_commit"] == manifest["motion_server_commit"]
    assert res["package_version"] == "2.0.0+test"

    # Missing required artifact must fail
    artifact.unlink()
    with pytest.raises(ValueError, match="packaged artifact missing"):
        verify_checkout.verify_checkout(pkg_root)

    # Missing manifest entirely must fail
    (pkg_root / "PACKAGE_MANIFEST.json").unlink()
    with pytest.raises(ValueError, match="missing PACKAGE_MANIFEST.json"):
        verify_checkout.verify_checkout(pkg_root)


@pytest.mark.skipif(shutil.which("dpkg-deb") is None, reason="dpkg-deb not installed")
def test_build_deb_produces_valid_readonly_installable_package(tmp_path):
    out_dir = tmp_path / "dist"
    cmd = [
        "bash",
        str(REPO_ROOT / "tools/packaging/build_deb.sh"),
        "--output-dir",
        str(out_dir),
        "--version",
        "2.0.0+pytest.1",
        "--without-deps",
        "--allow-missing-native",
        "--service-user",
        "niic",
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"stdout:\n{proc.stdout}\nstderr:\n{proc.stderr}"

    debs = list(out_dir.glob("hc-teleop-robotic_2.0.0+pytest.1_*.deb"))
    assert len(debs) == 1
    deb_path = debs[0]

    info = subprocess.check_output(["dpkg-deb", "--info", str(deb_path)], text=True)
    assert "Package: hc-teleop-robotic" in info
    assert "Version: 2.0.0+pytest.1" in info

    contents = subprocess.check_output(["dpkg-deb", "--contents", str(deb_path)], text=True)
    assert "./opt/hc-teleop-robotic/run.sh" in contents
    assert "./opt/hc-teleop-robotic/PACKAGE_MANIFEST.json" in contents
    assert "./lib/systemd/system/hc-teleop.service" in contents
    assert "./etc/default/hc-teleop" not in contents
    assert "./usr/bin/hc-teleop-units -> /opt/hc-teleop-robotic/tools/packaging/site_config.py" in contents
    assert "./usr/bin/hc-teleop -> /opt/hc-teleop-robotic/run.sh" in contents

    extract_dir = tmp_path / "extracted"
    subprocess.run(["dpkg-deb", "-x", str(deb_path), str(extract_dir)], check=True)
    installed_app = extract_dir / "opt/hc-teleop-robotic"
    assert not (installed_app / ".git").exists()
    unit = extract_dir / "lib/systemd/system/hc-teleop.service"
    assert not unit.is_symlink()
    service = unit.read_text()
    assert "User=niic" in service and "EnvironmentFile=" not in service
    assert "ExecStart=/usr/bin/python3 -I -B /opt/hc-teleop-robotic/tools/packaging/site_config.py launch" in service
    assert "StartLimitBurst=5" in service and "StartLimitIntervalSec=120" in service
    assert json.loads((installed_app / "tools/packaging/service.json").read_text()) == {"user": "niic", "home": ""}
    assert (installed_app / "middleware/sensors.yaml").is_file()
    assert (installed_app / "tools/packaging/systemd/hc-teleop.service").read_text() == service

    # Verify zero build-host paths remain in relocated install_motion text files (including extensionless ament_index)
    install_motion = installed_app / "install_motion"
    if install_motion.is_dir():
        repo_str = str(REPO_ROOT.resolve())
        leaked = []
        for fpath in install_motion.rglob("*"):
            if not fpath.is_file() or fpath.is_symlink():
                continue
            blob = fpath.read_bytes()
            if b"\x00" in blob:
                continue
            try:
                text = blob.decode("utf-8")
            except UnicodeDecodeError:
                continue
            if repo_str in text:
                leaked.append(str(fpath.relative_to(installed_app)))
        assert not leaked, f"Leaked build-host path in packaged text files: {leaked}"

    # Make extracted prefix strictly read-only to simulate root-owned /opt install
    def _chmod_ro(root: Path):
        for p in sorted(root.rglob("*"), reverse=True):
            if not p.is_symlink():
                p.chmod(p.stat().st_mode & ~0o222)
        root.chmod(root.stat().st_mode & ~0o222)

    def _chmod_rw(root: Path):
        root.chmod(root.stat().st_mode | stat.S_IWUSR)
        for p in root.rglob("*"):
            if not p.is_symlink():
                p.chmod(p.stat().st_mode | stat.S_IWUSR)

    runtime_dir = tmp_path / "writable_runtime"
    _chmod_ro(installed_app)
    try:
        # 1. verify_checkout blocks allow_missing_native=true by default, and passes with --allow-missing-native
        vc_strict = subprocess.run(
            [sys.executable, str(installed_app / "tools/runtime/verify_checkout.py"), "--root", str(installed_app)],
            capture_output=True,
            text=True,
            check=False,
        )
        assert vc_strict.returncode == 1
        assert "allow_missing_native=true" in vc_strict.stdout
        vc = subprocess.run(
            [
                sys.executable,
                str(installed_app / "tools/runtime/verify_checkout.py"),
                "--root",
                str(installed_app),
                "--allow-missing-native",
            ],
            capture_output=True,
            text=True,
            check=False,
        )
        assert vc.returncode == 0, vc.stdout + vc.stderr
        assert "package_manifest" in vc.stdout

        # 2. common_env.sh auto-selects writable runtime dir even when HC_TELEOP_RUNTIME_DIR is unset
        env_clean = {k: v for k, v in os.environ.items() if k != "HC_TELEOP_RUNTIME_DIR"}
        env_clean["XDG_STATE_HOME"] = str(tmp_path / "xdg_state")
        sh = subprocess.run(
            [
                "bash",
                "-c",
                f'source "{installed_app}/tools/runtime/common_env.sh"; hc_init_runtime_paths "{installed_app}"; printf "%s" "$HC_TELEOP_RUNTIME_DIR"',
            ],
            env=env_clean,
            capture_output=True,
            text=True,
            check=True,
        )
        assert sh.stdout == str(tmp_path / "xdg_state/hc-teleop-robotic")

        # 3. ConfigStore + TopicRecorder save sparse override and resolve paths to writable runtime_dir
        py_check = subprocess.run(
            [
                sys.executable,
                "-c",
                (
                    "import os, sys; from pathlib import Path; "
                    f"sys.path.insert(0, {str(installed_app)!r}); "
                    "from middleware.core.config import ConfigStore; "
                    "from middleware.core.recording.topic_recorder import TopicRecorder; "
                    f"store = ConfigStore(Path({str(installed_app / 'middleware/config.yaml')!r})); "
                    "cfg = store.load(); "
                    "cfg['ros']['domain_id'] = 77; "
                    "cfg['safety']['stop_on_startup'] = False; "
                    "store.save(cfg); "
                    "rec = TopicRecorder(cfg['ros']['recording'], store.path.parent); "
                    f"assert rec.directory == Path({str(runtime_dir / 'topic_recordings')!r}), rec.directory; "
                    f"assert (Path({str(runtime_dir)!r}) / 'local_state.yaml').is_file(); "
                    f"assert any((Path({str(runtime_dir)!r}) / 'robot_overrides').rglob('middleware.yaml')); "
                    "print('READONLY_DEB_RUNTIME_OK')"
                ),
            ],
            env={**{k: v for k, v in os.environ.items() if k != "HC_LOCAL_STATE_FILE"},
                     "HC_TELEOP_RUNTIME_DIR": str(runtime_dir)},
            capture_output=True,
            text=True,
            check=False,
        )
        assert py_check.returncode == 0, py_check.stdout + py_check.stderr
        assert "READONLY_DEB_RUNTIME_OK" in py_check.stdout
    finally:
        _chmod_rw(installed_app)


def test_control_process_heartbeat_timeout_strict_when_armed_and_drains_status(monkeypatch):
    from middleware.core.control.control_process import CoreProcessClient

    monkeypatch.delenv("HC_CONTROL_HEARTBEAT_TIMEOUT_SEC", raising=False)
    monkeypatch.delenv("HC_CONTROL_IDLE_HEARTBEAT_TIMEOUT_SEC", raising=False)
    client = CoreProcessClient({"enabled": True}, on_event=lambda *_a: None)
    try:
        # Disarmed / startup state uses relaxed idle timeout (5.0s)
        client._cache_snapshot({"state": "running", "command_mux": {"output_enabled": False}, "ownership": {"state": "OFF"}})
        assert client._heartbeat_timeout_sec() == 5.0
        # Armed state strictly enforces 1.0s fail-safe watchdog
        client._cache_snapshot({"state": "running", "command_mux": {"output_enabled": True}, "ownership": {"state": "OFF"}})
        assert client._heartbeat_timeout_sec() == 1.0
        # Active ownership state also strictly enforces 1.0s
        client._cache_snapshot({"state": "running", "command_mux": {"output_enabled": False}, "ownership": {"state": "MANUAL"}})
        assert client._heartbeat_timeout_sec() == 1.0
        # Pending status snapshot in queue refreshes _last_snapshot_received on drain
        import time

        client._last_snapshot_received = 0.0
        client.channels["status"].put({"state": "running", "snapshot_monotonic_ns": 999})
        deadline = time.monotonic() + 1.0
        while client._last_snapshot_received == 0.0 and time.monotonic() < deadline:
            client._drain_pending_status()
            if client._last_snapshot_received == 0.0:
                time.sleep(0.01)
        assert client._last_snapshot_received > 0.0
    finally:
        for val in client.channels.values():
            if hasattr(val, "close"):
                val.close()


def test_cap_soft_rtprio_for_fastdds_blocks_fifo80_while_allowing_hc_rtprio(monkeypatch):
    import resource
    from middleware.core.control import control_worker

    recorded: list[tuple[int, int]] = []
    monkeypatch.delenv("HC_RLIMIT_RTPRIO_CAP", raising=False)
    monkeypatch.setenv("HC_CONTROL_RTPRIO", "40")
    monkeypatch.setattr(resource, "getrlimit", lambda _k: (80, 80))
    monkeypatch.setattr(resource, "setrlimit", lambda _k, lim: recorded.append(lim))

    res = control_worker._cap_soft_rtprio_for_fastdds()
    assert res == 60
    assert recorded == [(60, 80)]

    # Already below cap (e.g. 50) is left untouched
    recorded.clear()
    monkeypatch.setattr(resource, "getrlimit", lambda _k: (50, 80))
    res2 = control_worker._cap_soft_rtprio_for_fastdds()
    assert res2 == 50
    assert recorded == []


def test_run_sh_symlink_resolves_project_root(tmp_path):
    symlink = tmp_path / "hc-teleop"
    symlink.symlink_to(REPO_ROOT / "run.sh")
    proc = subprocess.run(
        [str(symlink), "--help"],
        capture_output=True,
        text=True,
        check=True,
    )
    assert "Usage:" in proc.stdout or "teleop" in proc.stdout
    # Also verify PROJECT_ROOT resolves through symlink (not to tmp_path)
    check = subprocess.run(
        [
            "bash",
            "-lc",
            f'_P="$(readlink -f -- "{symlink}")"; echo "$(cd -- "$(dirname -- "$_P")" && pwd -P)"',
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    assert Path(check.stdout.strip()) == REPO_ROOT.resolve()




def test_site_environment_parsed_as_data_without_shell_execution(monkeypatch, tmp_path):
    marker = tmp_path / "must-not-run"
    env = tmp_path / "hc-teleop"
    env.write_text(
        "# comment\n; other comment\nROS_DOMAIN_ID=73\nHC_TELEOP_CONFIG_DIR=/wrong\n"
        'HC_REQUIRED_SENSOR_TOPICS="/head,/left wrist"\n'
        "HC_RECORDING_READINESS=0\nHC_AUTH_TOKEN='no $expansion = here'\n"
        f"HC_TEST_LITERAL=$(touch {marker})\n"
        "HC_LINES=abc\\\ndef\n"
    )
    called = []
    monkeypatch.setattr(site_config.os, "execv", lambda exe, args: called.append((exe, args)))
    monkeypatch.setattr(site_config.os, "environ", {})
    site_config.launch(tmp_path)
    assert called[0][1][1] == "teleop"
    assert os.environ["HC_TELEOP_CONFIG_DIR"] == str(tmp_path)
    assert os.environ["HC_RECORDING_READINESS"] == "0"
    assert os.environ["HC_SITE_ENV_LOADED"] == "1"
    assert os.environ["HC_STARTUP_STABLE_SEC"] == "10"
    assert os.environ["HC_CONTROL_START_DISABLED"] == "1"
    assert os.environ["HC_REQUIRED_SENSOR_TOPICS"] == "/head,/left wrist"
    assert os.environ["HC_AUTH_TOKEN"] == "no $expansion = here"
    assert os.environ["HC_TEST_LITERAL"] == f"$(touch {marker})"
    assert os.environ["HC_LINES"] == "abcdef"
    assert not marker.exists()
    for unsafe in ("BASH_ENV=/tmp/file", "LD_PRELOAD=evil.so", "PATH=/tmp", "NO_EQUALS", "HC_TOKEN='secret"):
        with pytest.raises(ValueError, match="line 1") as exc:
            site_config.read_environment(unsafe)
        assert "secret" not in str(exc.value)


def test_site_service_home_comes_from_target_passwd_not_installer_home(monkeypatch, tmp_path):
    monkeypatch.setattr(site_config, "PACKAGE", tmp_path)
    monkeypatch.setenv("HOME", "/root")
    info = site_config.pwd.struct_passwd(("robot", "x", 1005, 1005, "", "/srv/robot", "/bin/bash"))
    monkeypatch.setattr(site_config.pwd, "getpwnam", lambda name: {"robot": info}[name])
    meta = tmp_path / "service.json"
    meta.write_text('{"user":"robot","home":""}')
    assert site_config.service_identity()[1] == Path("/srv/robot")
    meta.write_text('{"user":"robot","home":"/data/pilot"}')
    assert site_config.service_identity()[1] == Path("/data/pilot")
    meta.write_text('{"user":"robot","home":"/root"}')
    with pytest.raises(SystemExit, match="invalid service home"):
        site_config.service_identity()
    meta.write_text('{"user":"missing","home":""}')
    with pytest.raises(SystemExit, match="Service user missing not found"):
        site_config.service_identity()


def test_site_units_reject_symlinks_and_review_binds_both_snapshots(tmp_path):
    system, vendor = tmp_path / "etc", tmp_path / "vendor"
    source = tmp_path / "home/HC-teleop-config"
    for name in site_config.UNITS:
        path = source / "systemd" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("[Unit]\nDescription=safe\n")
    system.mkdir()
    units = site_config.snapshot(source)
    changes, digest = site_config.reviewed_changes(units, system, vendor)
    assert changes and not list(system.iterdir())
    service = source / "systemd/hc-teleop.service"
    service.write_text("[Unit]\nDescription=changed\n")
    assert site_config.reviewed_changes(site_config.snapshot(source), system, vendor)[1] != digest
    installed = system / "hc-teleop.service"
    installed.write_text("[Unit]\nDescription=existing\n")
    assert site_config.reviewed_changes(units, system, vendor)[1] != digest
    installed.unlink()
    installed.symlink_to(service)
    with pytest.raises(SystemExit, match="system symlink"):
        site_config.reviewed_changes(units, system, vendor)
    service.unlink()
    service.symlink_to(tmp_path / "outside")
    with pytest.raises(SystemExit, match="regular unit"):
        site_config.snapshot(source)


def test_site_fresh_install_and_upgrade_refresh_only_unedited_defaults(tmp_path, monkeypatch):
    prefix = tmp_path / "app"
    package = prefix / "tools/packaging"
    monkeypatch.setattr(site_config, "PREFIX", prefix)
    monkeypatch.setattr(site_config, "PACKAGE", package)
    files = {
        "tools/packaging/systemd/hc-teleop.default": "HC_TELEOP_CONFIG_DIR=@CONFIG_DIR@\nHC_CONTROL_START_DISABLED=1\n",
        "tools/packaging/systemd/hc-teleop.service": "[Service]\nUser=robot\n",
        "tools/runtime/cpu_topology.env": "HC_CONTROL_CPU=3\n",
        "tools/runtime/shm_profile.default.xml": "<dds/>\n",
        "middleware/config.yaml": "robot_profiles:\n  root: ../adapters/robots\n",
        "middleware/sensors.yaml": "hands: auto\n",
        "adapters/robots/x1/profile.yaml": "model: x1\n",
        "adapters/robots/x1/motion/motion.yaml": "version: 1\n",
    }
    for name, body in files.items():
        dest = prefix / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        dest.write_text(body)

    def render(cmd, **kwargs):
        assert "--render-dir" in cmd and "--apply" not in cmd
        for name in site_config.UNITS:
            path = Path(cmd[2]) / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("[Unit]\nDescription=Test\n")

    monkeypatch.setattr(site_config.subprocess, "run", render)
    site = tmp_path / "HC-teleop-config"
    runtime = tmp_path / "runtime"
    site_config.configure_site(site, None, runtime)
    assert (site / "hc-teleop").read_text().startswith(f"HC_TELEOP_CONFIG_DIR={site}\n")
    assert (site / "local_state.yaml").resolve() == site / "state/local_state.yaml"
    assert (site / "local_state.yaml").read_text().strip() == "{}"
    assert "root: ../robots" in (site / "middleware/config.yaml").read_text()
    (site / "sensors.yaml").write_text("hands: disabled\n")
    (prefix / "middleware/sensors.yaml").write_text("hands: physical\n")
    (prefix / "adapters/robots/x1/motion/motion.yaml").write_text("version: 2\n")
    site_config.configure_site(site, None, runtime)
    assert (site / "sensors.yaml").read_text() == "hands: disabled\n"
    assert (site / "robots/x1/motion/motion.yaml").read_text() == "version: 2\n"


def test_site_state_migration_never_merges_conflicting_operator_files(tmp_path):
    state, runtime = tmp_path / "state", tmp_path / "runtime"
    state.mkdir()
    runtime.mkdir()
    (runtime / "local_state.yaml").write_text("old: 1")
    (state / "local_state.yaml").write_text("new: 2")
    with pytest.raises(SystemExit, match="Two state locations"):
        site_config.migrate_state(runtime, state)
    assert (runtime / "local_state.yaml").read_text() == "old: 1"
    assert (state / "local_state.yaml").read_text() == "new: 2"


def test_site_migration_reverses_only_exact_preseed_link(tmp_path):
    runtime, state = tmp_path / "runtime", tmp_path / "state"
    runtime.mkdir()
    state.mkdir()
    old, new = runtime / "local_state.yaml", state / "local_state.yaml"
    old.write_text("ros: {domain_id: 17}\n")
    old.chmod(0o664)
    new.symlink_to(old)
    site_config.migrate_state(runtime, state)
    site_config.migrate_state(runtime, state)
    assert not new.is_symlink()
    assert old.is_symlink() and old.resolve(strict=True) == new
    assert new.read_text() == "ros: {domain_id: 17}\n"
    assert stat.S_IMODE(new.stat().st_mode) == 0o600
    old.write_text("ros: {domain_id: 23}\n")
    assert new.read_text() == old.read_text()


def test_site_migration_rejects_indirect_foreign_and_circular_links(tmp_path):
    runtime, state = tmp_path / "runtime", tmp_path / "state"
    runtime.mkdir()
    state.mkdir()
    old, new = runtime / "local_state.yaml", state / "local_state.yaml"
    other = tmp_path / "other"
    old.write_text("unchanged")
    other.symlink_to(old)
    new.symlink_to(other)
    with pytest.raises(SystemExit, match="state link"):
        site_config.migrate_state(runtime, state)
    assert old.read_text() == "unchanged"
    new.unlink()
    new.symlink_to(old)
    old.unlink()
    old.symlink_to(new)
    with pytest.raises(SystemExit, match="state link"):
        site_config.migrate_state(runtime, state)
    assert new.is_symlink() and old.is_symlink()


@pytest.mark.parametrize("old", ["/etc/hc-robot/shm_profile.xml", "/opt/hc-teleop-robotic/tools/runtime/shm_profile.default.xml"])
def test_site_legacy_dds_path_changes_only_known_default_assignments(tmp_path, old):
    custom = "/srv/custom/profile.xml"
    site = tmp_path / "HC-teleop-config"
    original = f'# FASTRTPS_DEFAULT_PROFILES_FILE={old}\nFASTRTPS_DEFAULT_PROFILES_FILE="{old}"\nHC_TEST="{old}"\n'
    migrated = site_config.migrate_dds_path(original, site)
    assert f"# FASTRTPS_DEFAULT_PROFILES_FILE={old}\n" in migrated
    assert site_config.read_environment(migrated)["FASTRTPS_DEFAULT_PROFILES_FILE"] == str(site / "shm_profile.xml")
    assert site_config.read_environment(migrated)["HC_TEST"] == old
    original = f"FASTRTPS_DEFAULT_PROFILES_FILE={custom}\n"
    assert site_config.migrate_dds_path(original, site) == original


def test_site_cli_keeps_explicit_environment_preserves_arguments_and_marks_loading(monkeypatch, tmp_path):
    config = tmp_path / "my site"
    config.mkdir()
    (config / "hc-teleop").write_text("ROS_DOMAIN_ID=73\nHC_TEST='a b'\nHC_TELEOP_CONFIG_DIR=/wrong\n")
    called = []
    monkeypatch.setattr(site_config.os, "execv", lambda exe, args: called.append((exe, args)))
    monkeypatch.setattr(site_config.os, "geteuid", lambda: 1000)
    monkeypatch.setattr(site_config.os, "environ", {"ROS_DOMAIN_ID": "77", "HC_TELEOP_CONFIG_DIR": str(config)})
    argv = ["teleop", "--config", "directory with spaces/config.yaml", "--test"]
    site_config.main(["cli", *argv])
    assert called == [(str(REPO_ROOT / "run.sh"), [str(REPO_ROOT / "run.sh"), *argv])]
    assert os.environ["ROS_DOMAIN_ID"] == "77"
    assert os.environ["HC_SITE_ENV_LOADED"] == "1"
    assert os.environ["HC_RECORDING_READINESS"] == "1"
    assert os.environ["HC_STARTUP_STABLE_SEC"] == "10"
    assert os.environ["HC_CONTROL_START_DISABLED"] == "1"
    assert os.environ["HC_TEST"] == "a b"
    assert os.environ["HC_TELEOP_CONFIG_DIR"] == str(config)


@pytest.mark.skipif(shutil.which("dpkg-deb") is None, reason="dpkg-deb not installed")
def test_private_checkout_produces_service_readable_runtime(tmp_path):
    # dpkg installs as root but postinst drops privileges before reading these files.
    root = tmp_path / "private-checkout"
    shutil.copytree(REPO_ROOT / "tools/packaging", root / "tools/packaging")
    (root / "adapters").mkdir()
    for name in ("run.sh", "run_generic_controller.sh"):
        shutil.copyfile(REPO_ROOT / name, root / name)
    template = root / "tools/packaging/systemd/hc-teleop.default"
    template.chmod(0o600)
    template.parent.chmod(0o700)
    helper = root / "tools/private-helper"
    helper.write_text("#!/bin/sh\nexit 0\n")
    helper.chmod(0o700)
    out = tmp_path / "dist"
    subprocess.run([
        "bash", str(root / "tools/packaging/build_deb.sh"), "--output-dir", str(out),
        "--version", "2.0.0+pytest.2", "--without-deps", "--allow-missing-native",
    ], check=True, umask=0o077)
    dest = tmp_path / "unpacked"
    subprocess.run(["dpkg-deb", "-x", str(next(out.glob("*.deb"))), str(dest)], check=True, umask=0o022)
    app = dest / "opt/hc-teleop-robotic"
    for original, mode in ((template.parent, 0o755), (template, 0o644), (helper, 0o755)):
        assert stat.S_IMODE((app / original.relative_to(root)).stat().st_mode) == mode
        assert not original.stat().st_mode & 0o077
