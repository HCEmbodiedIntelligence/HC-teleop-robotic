"""Tests for systemd service drop-in RT limits, supervisor signal race, and orphan-free workers."""
from __future__ import annotations

import os
import queue
import signal
import subprocess
import sys
from pathlib import Path

import pytest


REPO_ROOT = Path(__file__).resolve().parents[1]


def test_install_slices_service_unit_dropin_and_validation(tmp_path):
    install_sh = REPO_ROOT / "tools/runtime/systemd/install_slices.sh"
    stub_dir = tmp_path / "bin"
    stub_dir.mkdir()
    sc_log = tmp_path / "systemctl.log"
    stub_sc = stub_dir / "systemctl"
    stub_sc.write_text(f'#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "{sc_log}"\n', encoding="utf-8")
    stub_sc.chmod(0o755)
    stub_visudo = stub_dir / "visudo"
    stub_visudo.write_text("#!/usr/bin/env bash\nexit 0\n", encoding="utf-8")
    stub_visudo.chmod(0o755)

    sysroot = tmp_path / "sysroot"
    env = {
        "PATH": f"{stub_dir}:/usr/bin:/bin",
        "HOME": str(tmp_path),
        "HC_INSTALL_ROOT": str(sysroot),
        "HC_INSTALL_ONLINE_CPUS": "0-11",
        "HC_INSTALL_SYSTEMCTL_BIN": str(stub_sc),
        "HC_INSTALL_VISUDO_BIN": str(stub_visudo),
    }

    res = subprocess.run(
        [
            "bash",
            str(install_sh),
            "--apply",
            "--no-allow-user",
            "--service-unit",
            "hc-teleop.service",
        ],
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    dropin = sysroot / "etc/systemd/system/hc-teleop.service.d/10-hc-rt-limits.conf"
    assert dropin.is_file(), res.stdout + res.stderr
    text = dropin.read_text(encoding="utf-8")
    assert "LimitRTPRIO=60:80" in text
    assert "LimitNICE=-20" in text
    assert "NoNewPrivileges=no" in text

    bad = subprocess.run(
        [
            "bash",
            str(install_sh),
            "--apply",
            "--no-allow-user",
            "--service-unit",
            "../evil.service",
        ],
        env={**env, "HC_INSTALL_ROOT": str(tmp_path / "sysroot_bad_svc")},
        capture_output=True,
        text=True,
        check=False,
    )
    assert bad.returncode == 2
    assert "invalid systemd service unit name" in bad.stderr
    assert not (tmp_path / "sysroot_bad_svc" / "etc/systemd/system").exists()

    bad_user = subprocess.run(
        [
            "bash",
            str(install_sh),
            "--apply",
            "--allow-user",
            "BAD USER!",
        ],
        env={**env, "HC_INSTALL_ROOT": str(tmp_path / "sysroot_bad_user")},
        capture_output=True,
        text=True,
        check=False,
    )
    assert bad_user.returncode == 2
    assert "invalid username" in bad_user.stderr
    assert not (tmp_path / "sysroot_bad_user" / "etc/systemd/system").exists()

    conflict = subprocess.run(
        [
            "bash",
            str(install_sh),
            "--render-dir",
            str(tmp_path / "conflict_render"),
            "--apply",
            "--no-allow-user",
        ],
        env={**env, "HC_INSTALL_ROOT": str(tmp_path / "sysroot_conflict")},
        capture_output=True,
        text=True,
        check=False,
    )
    assert conflict.returncode == 2
    assert "conflicting mode flags" in conflict.stderr
    assert not (tmp_path / "conflict_render").exists()
    assert not (tmp_path / "sysroot_conflict" / "etc/systemd/system").exists()

    dry_ok = subprocess.run(
        [
            "bash",
            str(install_sh),
            "--dry-run",
            "--service-unit",
            "hc-teleop.service",
        ],
        env=env,
        capture_output=True,
        text=True,
        check=True,
    )
    assert "=== hc-teleop.service.d/10-hc-rt-limits.conf ===" in dry_ok.stdout
    assert "LimitRTPRIO=60:80" in dry_ok.stdout
    assert "LimitNICE=-20" in dry_ok.stdout
    assert "NoNewPrivileges=no" in dry_ok.stdout

    dry_bad = subprocess.run(
        [
            "bash",
            str(install_sh),
            "--dry-run",
            "--service-unit",
            "../evil.service",
        ],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    assert dry_bad.returncode == 2
    assert "invalid systemd service unit name" in dry_bad.stderr


def test_install_slices_fence_system_ignores_exited_ext_rt_pid_toctou(tmp_path):
    install_sh = REPO_ROOT / "tools/runtime/systemd/install_slices.sh"
    stub_dir = tmp_path / "bin"
    stub_dir.mkdir()
    sc_log = tmp_path / "systemctl.log"
    stub_sc = stub_dir / "systemctl"
    stub_sc.write_text(f'#!/usr/bin/env bash\nprintf "%s\\n" "$*" >> "{sc_log}"\n', encoding="utf-8")
    stub_sc.chmod(0o755)

    fake_proc = tmp_path / "fake_proc"
    pid_dir = fake_proc / "9999"
    pid_dir.mkdir(parents=True)
    (pid_dir / "cgroup").write_text("0::/user.slice/user-1000.slice/session-1.scope\n", encoding="utf-8")

    # Simulate PID 9999 exiting right as hc-move-to-slice tries to move it.
    toctou_mover = stub_dir / "toctou_mover"
    toctou_mover.write_text(
        f'#!/usr/bin/env bash\nrm -rf "{pid_dir}"\nexit 1\n',
        encoding="utf-8",
    )
    toctou_mover.chmod(0o755)

    res = subprocess.run(
        ["bash", str(install_sh), "--apply", "--fence-system", "--no-allow-user"],
        env={
            "PATH": f"{stub_dir}:/usr/bin:/bin",
            "HOME": str(tmp_path),
            "HC_INSTALL_ROOT": str(tmp_path / "sysroot"),
            "HC_INSTALL_ONLINE_CPUS": "0-11",
            "HC_INSTALL_SYSTEMCTL_BIN": str(stub_sc),
            "HC_INSTALL_EXT_RT_PIDS": "9999",
            "HC_INSTALL_PROC_ROOT": str(fake_proc),
            "HC_INSTALL_MOVER_BIN": str(toctou_mover),
        },
        capture_output=True,
        text=True,
        check=True,
    )
    assert "ERROR:" not in res.stderr
    sc_lines = sc_log.read_text(encoding="utf-8").splitlines()
    assert any("user.slice AllowedCPUs=0,8-11" in line for line in sc_lines)
    assert any("system.slice AllowedCPUs=0,8-11" in line for line in sc_lines)


def test_install_slices_fence_pattern_covers_active_teleop_rt_processes():
    text = (REPO_ROOT / "tools/runtime/systemd/install_slices.sh").read_text(encoding="utf-8")
    for pattern in (
        "umanoid_motion_control_node",
        "ontroller_v2_3_ros2_cpp",
        "ontrol_v2_3_ros2",
        "penarmx_hc_robot_adapter",
        "control-actor",
        "(^|/|[[:space:]])[t]est_redis([[:space:]]|$)",
        '{ read -r _tcomm < "${_comm}"; } 2>/dev/null || continue',
    ):
        assert pattern in text


def test_process_supervisor_does_not_spawn_if_sigterm_arrives_during_slice_entry(monkeypatch):
    from tools.runtime import process_supervisor

    spawned = []
    closed_fds = []

    def fake_enter(_slice_unit, _tag):
        os.kill(os.getpid(), signal.SIGTERM)
        return True

    def fake_popen(*args, **kwargs):
        spawned.append((args, kwargs))
        raise AssertionError("child should not be spawned after SIGTERM")

    monkeypatch.setattr(process_supervisor, "_enter_target_slice", fake_enter)
    monkeypatch.setattr(process_supervisor.subprocess, "Popen", fake_popen)
    monkeypatch.setattr(process_supervisor.os, "setsid", lambda: None)
    monkeypatch.setattr(process_supervisor.os, "getpgrp", os.getpid)
    monkeypatch.setattr(process_supervisor.os, "close", lambda fd: closed_fds.append(fd))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "process_supervisor.py",
            "--parent",
            str(os.getppid()),
            "--slice",
            "hc-rt.slice",
            "--pass-fd",
            "42",
            "--",
            "echo",
            "hi",
        ],
    )

    rc = process_supervisor.main()
    assert rc == 1
    assert spawned == []
    assert closed_fds == [42]


def test_process_supervisor_skips_slice_entry_if_sigterm_arrives_early(monkeypatch):
    from tools.runtime import process_supervisor

    slice_calls = []
    spawned = []
    closed_fds = []
    real_signal = signal.signal

    def fake_signal(sig, handler):
        prev = real_signal(sig, handler)
        if sig == signal.SIGTERM:
            os.kill(os.getpid(), signal.SIGTERM)
        return prev

    monkeypatch.setattr(process_supervisor.signal, "signal", fake_signal)
    monkeypatch.setattr(process_supervisor, "_enter_target_slice", lambda u, t: slice_calls.append((u, t)) or True)
    monkeypatch.setattr(process_supervisor.subprocess, "Popen", lambda *a, **kw: spawned.append((a, kw)))
    monkeypatch.setattr(process_supervisor.os, "setsid", lambda: None)
    monkeypatch.setattr(process_supervisor.os, "getpgrp", os.getpid)
    monkeypatch.setattr(process_supervisor.os, "close", lambda fd: closed_fds.append(fd))
    monkeypatch.setattr(
        sys,
        "argv",
        [
            "process_supervisor.py",
            "--parent",
            str(os.getppid()),
            "--slice",
            "hc-rt.slice",
            "--pass-fd",
            "43",
            "--",
            "echo",
            "hi",
        ],
    )

    saved_handlers = {sig: signal.getsignal(sig) for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM)}
    try:
        rc = process_supervisor.main()
    finally:
        for sig, prev in saved_handlers.items():
            real_signal(sig, prev)

    assert rc == 1
    assert slice_calls == []
    assert spawned == []
    assert closed_fds == [43]


def test_process_supervisor_sigkill_does_not_kill_supervisor_itself(tmp_path):
    import time

    supervisor = REPO_ROOT / "tools/runtime/process_supervisor.py"
    marker = tmp_path / "child.pid"
    child_code = (
        "import os, signal, time; from pathlib import Path; "
        "signal.signal(signal.SIGTERM, signal.SIG_IGN); "
        f"Path({str(marker)!r}).write_text(str(os.getpid())); "
        "time.sleep(60)"
    )
    proc = subprocess.Popen(
        [
            sys.executable,
            str(supervisor),
            "--parent",
            str(os.getpid()),
            "--grace",
            "0.15",
            "--",
            sys.executable,
            "-c",
            child_code,
        ],
        start_new_session=True,
    )
    child_pid = None
    try:
        deadline = time.monotonic() + 5.0
        while not marker.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert marker.exists(), "stubborn child did not start"
        child_pid = int(marker.read_text(encoding="utf-8"))
        proc.send_signal(signal.SIGTERM)
        rc = proc.wait(timeout=5.0)
        # Supervisor must NOT SIGKILL itself (which would yield -9); it must kill
        # group members individually, wait() the child, and return 128 + SIGKILL.
        assert rc == 128 + signal.SIGKILL
        assert not Path(f"/proc/{child_pid}").exists() or (
            Path(f"/proc/{child_pid}/stat").read_text().rsplit(")", 1)[1].split()[0] == "Z"
        )
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=2.0)
        if child_pid is not None:
            try:
                os.kill(child_pid, signal.SIGKILL)
            except OSError:
                pass


def test_reusable_mcap_writer_exits_when_parent_changes(monkeypatch):
    from middleware.core.recording import mcap_writer_worker

    ppids = iter([1000, 1000, 1])
    seen = []

    def fake_getppid():
        val = next(ppids)
        seen.append(val)
        return val

    monkeypatch.setattr(mcap_writer_worker.mp, "parent_process", lambda: None)
    monkeypatch.setattr(mcap_writer_worker.os, "getppid", fake_getppid)
    control = queue.Queue()

    mcap_writer_worker._reusable_writer_process(
        control=control,
        event_queue=queue.Queue(),
        messages=None,
        errors=queue.Queue(),
        ready=None,
        finish=None,
        accepted=None,
        queued_bytes=None,
        ingress_lock=None,
        finished=None,
        parent_poll_timeout=0.01,
    )
    assert seen == [1000, 1000, 1]
    assert list(ppids) == []

    # Also verify that if parent exited before a dequeued request starts,
    # _reusable_writer_process returns without calling _mcap_writer_process.
    writer_called = []
    ppids2 = iter([2000, 1])
    monkeypatch.setattr(mcap_writer_worker.os, "getppid", lambda: next(ppids2))
    monkeypatch.setattr(mcap_writer_worker, "_mcap_writer_process", lambda *a, **kw: writer_called.append(a))
    control2 = queue.Queue()
    control2.put(("/tmp/should_not_open.mcap", {}, None))
    mcap_writer_worker._reusable_writer_process(
        control=control2,
        event_queue=queue.Queue(),
        messages=None,
        errors=queue.Queue(),
        ready=None,
        finish=None,
        accepted=None,
        queued_bytes=None,
        ingress_lock=None,
        finished=None,
        parent_poll_timeout=0.01,
    )
    assert writer_called == []
    assert list(ppids2) == []


def test_mcap_writer_exits_and_seals_on_parent_exit_under_continuous_busy_queue(tmp_path, monkeypatch):
    import threading
    from mcap.reader import make_reader
    from middleware.core.recording import mcap_writer_worker

    class _Counter:
        def __init__(self, initial: int = 0):
            self._lock = threading.Lock()
            self.value = initial

        def get_lock(self):
            return self._lock

        def get_obj(self):
            return self

    class _BusyQueue:
        def __init__(self):
            self.count = 0

        def get_nowait(self):
            self.count += 1
            return {
                "topic": "/events/busy",
                "stamp_ns": 1_700_000_000_000_000_000 + self.count,
                "payload": {"seq": self.count},
                "_queue_bytes": 64,
            }

        def get(self, timeout=None):
            raise AssertionError("busy queue should never hit idle get()")

    clock = {"now": 100.0}
    parent_alive = {"ppid": 3000}
    ppid_calls = []
    busy_q = _BusyQueue()

    def fake_monotonic():
        # Stay within the 0.25s throttle on batch 2, then cross 0.25s after batch 2.
        if busy_q.count >= 512:
            clock["now"] = 100.30
            parent_alive["ppid"] = 1
        elif busy_q.count >= 256:
            clock["now"] = 100.10
        return clock["now"]

    def fake_getppid():
        ppid_calls.append(parent_alive["ppid"])
        return parent_alive["ppid"]

    monkeypatch.setattr(mcap_writer_worker, "_lower_recording_priority", lambda *a, **kw: None)
    monkeypatch.setattr(mcap_writer_worker.mp, "parent_process", lambda: None)
    monkeypatch.setattr(mcap_writer_worker.os, "getppid", fake_getppid)
    monkeypatch.setattr(mcap_writer_worker.time, "monotonic", fake_monotonic)

    mcap_path = tmp_path / "busy_orphan.mcap"
    messages = _Counter(0)
    accepted = _Counter(10_000)
    queued_bytes = _Counter(10_000 * 64)
    error_q = queue.Queue()
    ready_ev = threading.Event()
    finish_ev = threading.Event()

    mcap_writer_worker._mcap_writer_process(
        path=str(mcap_path),
        event_queue=busy_q,
        messages=messages,
        error_queue=error_q,
        ready_event=ready_ev,
        metadata={"session": "busy-orphan-test"},
        finish_event=finish_ev,
        accepted=accepted,
        queued_bytes=queued_bytes,
        ingress_lock=threading.Lock(),
        expected_ppid=3000,
    )

    assert ready_ev.is_set()
    assert error_q.empty(), error_q.get_nowait()
    assert busy_q.count == 512
    assert messages.value == 512
    # Checked on iteration 1 (100.0), throttled on iteration 2 (100.10), checked on iteration 3 (100.30).
    assert ppid_calls == [3000, 1]
    assert mcap_path.is_file()
    with mcap_path.open("rb") as fh:
        reader = make_reader(fh)
        summary = reader.get_summary()
        assert summary is not None and summary.statistics is not None
        assert summary.statistics.message_count == 512


def test_background_process_preserves_sched_idle_under_fenced_user_slice(tmp_path, monkeypatch):
    from middleware.core.recording import background_process
    from tools.runtime import process_policy

    online_file = tmp_path / "online"
    online_file.write_text("0-11\n", encoding="utf-8")

    class _FakePolicy:
        applied_nice = True
        applied_slice = False

    monkeypatch.setattr(process_policy, "apply_process_role", lambda *a, **kw: _FakePolicy())
    monkeypatch.setattr(process_policy, "current_systemd_slice", lambda *_a, **_kw: "user-1000.slice")
    monkeypatch.setattr(process_policy, "_detect_cgroup_cpuset", lambda *_a, **_kw: {0, 8, 9, 10, 11})
    monkeypatch.setattr(process_policy, "_detect_online_cpus", lambda *_a, **_kw: set(range(12)))
    monkeypatch.setattr(process_policy, "is_hc_slice_or_fenced_cgroup", lambda **_kw: True)
    monkeypatch.setattr(background_process.os, "sched_getaffinity", lambda _pid: {0, 8, 9, 10, 11})

    # Temporarily patch online_path check by calling with real default path mocked via open
    real_open = open

    def fake_open(path, *args, **kwargs):
        if path == "/sys/devices/system/cpu/online":
            return real_open(online_file, *args, **kwargs)
        return real_open(path, *args, **kwargs)

    monkeypatch.setattr("builtins.open", fake_open)
    background_process._init_artifact_worker_scheduling(
        process_name="hc-artifact-worker",
        online_path="/sys/devices/system/cpu/online",
    )
    assert background_process._artifact_cpus == frozenset({0, 8, 9, 10, 11})
    assert len(background_process._artifact_online_cpus) == 12


def test_background_process_does_not_enable_partitioning_on_degraded_host_in_hc_background_slice(tmp_path, monkeypatch):
    from middleware.core.recording import background_process
    from tools.runtime import process_policy

    online_file = tmp_path / "online_4"
    online_file.write_text("0-3\n", encoding="utf-8")

    class _FakePolicy:
        applied_nice = True
        applied_slice = True

    monkeypatch.setattr(process_policy, "apply_process_role", lambda *a, **kw: _FakePolicy())
    monkeypatch.setattr(process_policy, "current_systemd_slice", lambda *_a, **_kw: "hc-background.slice")
    monkeypatch.setattr(process_policy, "_detect_cgroup_cpuset", lambda *_a, **_kw: {0, 1, 2, 3})
    monkeypatch.setattr(process_policy, "_detect_online_cpus", lambda *_a, **_kw: {0, 1, 2, 3})
    monkeypatch.setattr(background_process.os, "sched_getaffinity", lambda _pid: {0, 1, 2, 3})

    real_open = open

    def fake_open(path, *args, **kwargs):
        if path == "/sys/devices/system/cpu/online":
            return real_open(online_file, *args, **kwargs)
        return real_open(path, *args, **kwargs)

    monkeypatch.setattr("builtins.open", fake_open)
    background_process._init_artifact_worker_scheduling(
        process_name="hc-artifact-worker",
        online_path="/sys/devices/system/cpu/online",
    )
    assert background_process._artifact_cpus == frozenset()
    assert background_process._artifact_online_cpus == frozenset()


def test_mcap_writer_parent_guard_detects_early_reparent_via_mp_parent_process(monkeypatch):
    from types import SimpleNamespace
    from middleware.core.recording import mcap_writer_worker

    # Simulate parent PID 5000 already dead & reparented to PID 1 before worker reaches its loop.
    fake_parent = SimpleNamespace(pid=5000, is_alive=lambda: False)
    monkeypatch.setattr(mcap_writer_worker.mp, "parent_process", lambda: fake_parent)
    monkeypatch.setattr(mcap_writer_worker.os, "getppid", lambda: 1)

    guard_ppid, guard_parent = mcap_writer_worker._resolve_parent_guard()
    assert guard_ppid == 5000
    assert mcap_writer_worker._parent_exited(guard_ppid, guard_parent) is True


def test_install_slices_render_dir_emits_service_dropin_and_rescues_humanoid_driver(tmp_path):
    script = REPO_ROOT / "tools/runtime/systemd/install_slices.sh"
    text = script.read_text(encoding="utf-8")
    assert "[h]umanoid_driver_runtime_node" in text
    assert "$(cat" not in text

    render_dir = tmp_path / "rendered"
    res = subprocess.run(
        [
            "bash",
            str(script),
            "--render-dir",
            str(render_dir),
            "--service-unit",
            "hc-teleop.service",
        ],
        capture_output=True,
        text=True,
        env={**os.environ, "HC_CI_PYTHON": sys.executable, "HC_INSTALL_ONLINE_CPUS": "0-11"},
    )
    assert res.returncode == 0, res.stderr
    dropin = render_dir / "hc-teleop.service.d" / "10-hc-rt-limits.conf"
    assert dropin.is_file()
    body = dropin.read_text(encoding="utf-8")
    assert "LimitRTPRIO=60:80" in body
    assert "LimitNICE=-20" in body
    assert "NoNewPrivileges=no" in body

