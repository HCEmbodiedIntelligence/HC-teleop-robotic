#!/usr/bin/env bash
# Unified Phase 2 isolated ROS 2 Humble + headless PyBullet test runner.
#
# Runs every suite listed in `tools/ci/ros_python_tests.txt` under
# `ROS_LOCALHOST_ONLY=1` with a dedicated per-file `ROS_DOMAIN_ID` (never touching
# real-robot LAN domain 14) so DDS discovery from one file cannot leak into another.
# Enforces `tools/ci/metric_gate.py` against `tests/fixtures/ci-baseline.json`.
set -euo pipefail
ulimit -n 65535 2>/dev/null || ulimit -n 16384 2>/dev/null || true
ulimit -r 0 2>/dev/null || true

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "${PROJECT_ROOT}"

PYTHON_BIN="${HC_CI_PYTHON:-/usr/bin/python3}"
if [[ ! -x "${PYTHON_BIN}" ]]; then
  PYTHON_BIN="$(command -v python3)"
fi

if [[ -f /opt/ros/humble/setup.bash ]]; then
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
else
  echo "[ros-ci] ERROR: /opt/ros/humble/setup.bash not found" >&2
  exit 1
fi

PY_PATHS="${PROJECT_ROOT}:${PROJECT_ROOT}/upload_client"
if [[ -d "${PROJECT_ROOT}/.deps" ]]; then
  PY_PATHS="${PY_PATHS}:${PROJECT_ROOT}/.deps"
fi
export PYTHONPATH="${PY_PATHS}${PYTHONPATH:+:${PYTHONPATH}}"
export PYTHONDONTWRITEBYTECODE=1
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export ROS_LOCALHOST_ONLY=1
export HC_LOCAL_STATE_FILE="${HC_LOCAL_STATE_FILE:-off}"

echo "[ros-ci] Using Python: $("${PYTHON_BIN}" --version) (${PYTHON_BIN})"

if [[ ! -f "${PROJECT_ROOT}/src/humanoid_motion_server/package.xml" ]]; then
  echo "[ros-ci] SKIPPED motion colcon build: submodules not checked out (not counted as coverage)"
fi

TMP_DIR="$(mktemp -d -t hc-ros-ci-XXXXXX)"
trap 'rm -rf "${TMP_DIR}"' EXIT

"${PYTHON_BIN}" - "${PROJECT_ROOT}" "${TMP_DIR}" <<'PY'
import os
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(sys.argv[1]) / "tools" / "ci"))
import metric_gate  # noqa: E402

root = Path(sys.argv[1])
tmp_dir = Path(sys.argv[2])
manifest = root / "tools" / "ci" / "ros_python_tests.txt"
files = [
    line.strip()
    for line in manifest.read_text(encoding="utf-8").splitlines()
    if line.strip() and not line.strip().startswith("#")
]

total_passed = 0
total_failed = 0
total_skipped = 0
failed_files: list[str] = []

for idx, test_file in enumerate(files):
    xml_path = tmp_dir / f"junit_{idx:03d}.xml"
    env = os.environ.copy()
    env["ROS_LOCALHOST_ONLY"] = "1"
    # test_isolated_runtime_ros.py explicitly requires domain 231; keep all others distinct in 150..224.
    env["ROS_DOMAIN_ID"] = "231" if "isolated_runtime_ros" in test_file else str(150 + (idx % 75))
    proc = subprocess.run(
        [sys.executable, "-m", "pytest", test_file, "-q", "--tb=short", f"--junitxml={xml_path}"],
        cwd=str(root),
        env=env,
        text=True,
    )
    if xml_path.is_file():
        counts = metric_gate.parse_junit_counts(xml_path)
        total_passed += counts["passed"]
        total_failed += counts["failed"]
        total_skipped += counts["skipped"]
    if proc.returncode != 0:
        failed_files.append(test_file)
        if not xml_path.is_file():
            total_failed += 1

print(
    f"[ros-ci] Isolated ROS 2 / PyBullet summary ({len(files)} suites): "
    f"{total_passed} passed, {total_failed} failed, {total_skipped} skipped"
)
if failed_files:
    print("[ros-ci] Failed suites:", ", ".join(failed_files), file=sys.stderr)
    sys.exit(1)

rc = metric_gate.main([
    "suite",
    "--name", "ros2_isolated",
    "--passed", str(total_passed),
    "--failed", str(total_failed),
    "--skipped", str(total_skipped),
])
sys.exit(rc)
PY

echo "[ros-ci] All Phase 2 isolated ROS 2 & PyBullet checks passed."
