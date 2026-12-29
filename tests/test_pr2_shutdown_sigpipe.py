"""Regression tests ensuring logging process substitutions survive SIGTERM during graceful shutdown."""
from __future__ import annotations

import os
import signal
import subprocess
import time
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[1]


def test_launcher_process_substitutions_ignore_sigterm():
    for rel in ("adapters/start.sh", "middleware/start.sh"):
        text = (REPO_ROOT / rel).read_text(encoding="utf-8")
        for line in text.splitlines():
            if "> >(" in line:
                assert "trap '' HUP INT TERM;" in line, f"unprotected process substitution in {rel}: {line}"
            if ">(systemd-cat" in line:
                raise AssertionError(f"unprotected systemd-cat substitution in {rel}: {line}")


def test_sigterm_to_launcher_group_preserves_child_shutdown_logs_without_sigpipe(tmp_path: Path):
    log_file = tmp_path / "solver.log"
    ready_file = tmp_path / "ready"
    exit_file = tmp_path / "child_rc"

    child_script = tmp_path / "fake_solver.py"
    child_script.write_text(
        f"""import signal, sys, time
from pathlib import Path
stopping = False
def on_term(_sig, _frame):
    global stopping
    stopping = True
signal.signal(signal.SIGTERM, on_term)
print("SOLVER_READY", flush=True)
Path({str(ready_file)!r}).write_text("1")
while not stopping:
    time.sleep(0.02)
time.sleep(0.15)
print("SOLVER_GRACEFUL_SHUTDOWN_OK", flush=True)
Path({str(exit_file)!r}).write_text("0")
""",
        encoding="utf-8",
    )

    launcher = tmp_path / "launcher.sh"
    launcher.write_text(
        f"""#!/usr/bin/env bash
set -euo pipefail
PIDS=()
cleanup() {{
  for p in "${{PIDS[@]}}"; do
    kill -TERM "-${{p}}" 2>/dev/null || kill -TERM "${{p}}" 2>/dev/null || true
  done
  for p in "${{PIDS[@]}}"; do
    wait "${{p}}" 2>/dev/null || true
  done
}}
trap cleanup EXIT
trap 'exit 0' HUP INT TERM
setsid python3 -u "{child_script}" > >(trap '' HUP INT TERM; exec tee --output-error=warn "{log_file}" /dev/null 2>/dev/null) 2>&1 &
PIDS+=("$!")
wait "${{PIDS[0]}}"
""",
        encoding="utf-8",
    )
    launcher.chmod(0o755)

    proc = subprocess.Popen(["bash", str(launcher)], start_new_session=True)
    try:
        deadline = time.monotonic() + 5.0
        while not ready_file.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert ready_file.exists(), "fake solver did not start"
        # Simulate systemctl stop / run.sh sending SIGTERM to launcher's process group
        os.killpg(proc.pid, signal.SIGTERM)
        proc.wait(timeout=5.0)
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=2.0)

    assert exit_file.exists() and exit_file.read_text() == "0"
    logged = log_file.read_text(encoding="utf-8")
    assert "SOLVER_READY" in logged
    assert "SOLVER_GRACEFUL_SHUTDOWN_OK" in logged


def test_launcher_cleanup_disarms_signals_and_survives_double_sigterm(tmp_path: Path):
    for rel in ("adapters/start.sh", "middleware/start.sh"):
        text = (REPO_ROOT / rel).read_text(encoding="utf-8")
        cleanup_start = text.index("cleanup() {")
        cleanup_body = text[cleanup_start : text.index("\n}", cleanup_start) + 2]
        assert "_CLEANED=1" in cleanup_body
        assert "trap '' HUP INT TERM" in cleanup_body
        assert cleanup_body.index("_CLEANED=1") < cleanup_body.index("trap '' HUP INT TERM") < cleanup_body.index("hc_stop_pids")

    ready_file = tmp_path / "ready"
    term_seen_file = tmp_path / "term_seen"
    done_file = tmp_path / "graceful_done"
    child_script = tmp_path / "slow_child.py"
    child_script.write_text(
        f"""import signal, time
from pathlib import Path
stopping = False
def on_term(_sig, _frame):
    global stopping
    stopping = True
    Path({str(term_seen_file)!r}).write_text("1")
signal.signal(signal.SIGTERM, on_term)
Path({str(ready_file)!r}).write_text("1")
while not stopping:
    time.sleep(0.01)
time.sleep(0.35)
Path({str(done_file)!r}).write_text("GRACEFUL_OK")
""",
        encoding="utf-8",
    )

    common_env = REPO_ROOT / "tools/runtime/common_env.sh"
    launcher = tmp_path / "double_term_launcher.sh"
    launcher.write_text(
        f"""#!/usr/bin/env bash
set -euo pipefail
source "{common_env}"
PIDS=()
_CLEANED=0
cleanup() {{
  if [[ "${{_CLEANED}}" -eq 1 ]]; then return; fi
  _CLEANED=1
  trap '' HUP INT TERM
  hc_stop_pids "${{PIDS[@]}}"
}}
trap cleanup EXIT
trap 'exit 0' HUP INT TERM
setsid /usr/bin/python3 -u "{child_script}" &
PIDS+=("$!")
wait "${{PIDS[0]}}"
""",
        encoding="utf-8",
    )
    launcher.chmod(0o755)

    proc = subprocess.Popen(["bash", str(launcher)], start_new_session=True)
    try:
        deadline = time.monotonic() + 5.0
        while not ready_file.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert ready_file.exists(), "slow child did not start"

        # First SIGTERM enters cleanup() -> hc_stop_pids -> wait.
        os.kill(proc.pid, signal.SIGTERM)
        deadline = time.monotonic() + 5.0
        while not term_seen_file.exists() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert term_seen_file.exists(), "child did not receive first SIGTERM"

        # Second SIGTERM during cleanup() must NOT interrupt hc_stop_pids/wait.
        os.kill(proc.pid, signal.SIGTERM)
        time.sleep(0.05)
        assert proc.poll() is None, "launcher exited prematurely on second SIGTERM before child finished"

        proc.wait(timeout=5.0)
        assert done_file.exists() and done_file.read_text(encoding="utf-8") == "GRACEFUL_OK"
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGKILL)
            proc.wait(timeout=2.0)


def test_middleware_start_redacts_lan_token_in_pipe_and_systemd_modes(tmp_path: Path):
    text = (REPO_ROOT / "middleware/start.sh").read_text(encoding="utf-8")
    server_block = text[text.index('log "启动前端'):]
    systemd_branch = server_block[
        server_block.index('if [[ "${_HC_JOURNAL_MODE}" == "systemd" ]]; then') : server_block.index(
            'elif [[ "${_HC_JOURNAL_MODE}" == "pipe" ]]; then'
        )
    ]
    pipe_branch = server_block[
        server_block.index('elif [[ "${_HC_JOURNAL_MODE}" == "pipe" ]]; then') : server_block.index("\nelse\n")
    ]
    for label, branch in (("systemd", systemd_branch), ("pipe", pipe_branch)):
        assert "sed -u -E" in branch, f"missing LAN token redaction in {label} mode"
        assert "[REDACTED]" in branch, f"missing [REDACTED] replacement in {label} mode"
        assert "trap '' HUP INT TERM;" in branch, f"missing signal protection in {label} mode"

    # Exercise both exact redaction pipelines end-to-end and verify $! is still setsid/child PID
    # and both stdout + stderr LAN session tokens are redacted.
    secret = "SuperSecretLanToken42"
    pid_file = tmp_path / "child_pid"
    pipe_journal_out = tmp_path / "pipe_journal.log"
    stub_bin = tmp_path / "bin"
    stub_bin.mkdir()
    stub_cat = stub_bin / "systemd-cat"
    stub_cat.write_text(f'#!/usr/bin/env bash\ncat > "{pipe_journal_out}"\n', encoding="utf-8")
    stub_cat.chmod(0o755)

    emitter = tmp_path / "emit_token.py"
    emitter.write_text(
        f"""import os, sys
from pathlib import Path
Path({str(pid_file)!r}).write_text(str(os.getpid()))
print("[auth] LAN session token (use to log in): {secret}", flush=True)
print("[auth] LAN session token: {secret}", file=sys.stderr, flush=True)
print("NORMAL_LINE_OK", flush=True)
""",
        encoding="utf-8",
    )

    systemd_script = (
        f'setsid /usr/bin/python3 -u "{emitter}" '
        "> >(trap '' HUP INT TERM; exec sed -u -E 's/(\\[auth\\] LAN session token[^:]*:[[:space:]]*).*/\\1[REDACTED]/') 2>&1 &\n"
        'SERVER_PID="$!"\n'
        'wait "${SERVER_PID}"\n'
        'sleep 0.05\n'
        'printf "BG_PID=%s\\n" "${SERVER_PID}"\n'
    )
    res_systemd = subprocess.run(["bash", "-c", systemd_script], capture_output=True, text=True, check=True)
    child_pid_systemd = pid_file.read_text(encoding="utf-8").strip()
    assert f"BG_PID={child_pid_systemd}" in res_systemd.stdout
    assert secret not in res_systemd.stdout
    assert secret not in res_systemd.stderr
    assert "[auth] LAN session token (use to log in): [REDACTED]" in res_systemd.stdout
    assert "[auth] LAN session token: [REDACTED]" in res_systemd.stdout
    assert "NORMAL_LINE_OK" in res_systemd.stdout

    pid_file.unlink()
    pipe_script = (
        f'export PATH="{stub_bin}:$PATH"\n'
        f'setsid /usr/bin/python3 -u "{emitter}" '
        "> >(trap '' HUP INT TERM; exec tee --output-error=warn >(trap '' HUP INT TERM; sed -u -E 's/(\\[auth\\] LAN session token[^:]*:[[:space:]]*).*/\\1[REDACTED]/' | systemd-cat -t hc-middleware) /dev/null 2>/dev/null) 2>&1 &\n"
        'SERVER_PID="$!"\n'
        'wait "${SERVER_PID}"\n'
        'sleep 0.05\n'
        'printf "BG_PID=%s\\n" "${SERVER_PID}"\n'
    )
    res_pipe = subprocess.run(["bash", "-c", pipe_script], capture_output=True, text=True, check=True)
    child_pid_pipe = pid_file.read_text(encoding="utf-8").strip()
    assert f"BG_PID={child_pid_pipe}" in res_pipe.stdout
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and (not pipe_journal_out.exists() or "NORMAL_LINE_OK" not in pipe_journal_out.read_text(encoding="utf-8")):
        time.sleep(0.02)
    journal_text = pipe_journal_out.read_text(encoding="utf-8")
    assert secret not in journal_text
    assert "[auth] LAN session token (use to log in): [REDACTED]" in journal_text
    assert "[auth] LAN session token: [REDACTED]" in journal_text
    assert "NORMAL_LINE_OK" in journal_text
