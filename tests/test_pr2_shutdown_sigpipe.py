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
