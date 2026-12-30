#!/usr/bin/env bash
# Unified Phase 1 fast verification runner for both local development and GitHub Actions
# (free ubuntu-latest, zero ROS 2 required).
#
# Runs:
#   1. Python bytecode syntax check (`compileall`)
#   2. Shell script syntax check (`bash -n`)
#   3. CI guardrail self-tests (`tools/ci/test_*.py`)
#   4. Frontend Node built-in suites (`tools/ci/fast_cjs_tests.txt`)
#   5. Standalone zero-ROS upload_client tests (`tools/ci/fast_upload_tests.txt`) + metric gate
#   6. Curated pure-Python regression suite (`tools/ci/fast_python_tests.txt`) + metric gate
#
# Override interpreter in clean CI venvs with HC_CI_PYTHON (defaults to /usr/bin/python3
# locally so Conda never hijacks the ROS 2 Humble Python 3.10 ABI).
set -euo pipefail
ulimit -n 65535 2>/dev/null || ulimit -n 16384 2>/dev/null || true
ulimit -r 0 2>/dev/null || true

PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "${PROJECT_ROOT}"

PYTHON_BIN="${HC_CI_PYTHON:-/usr/bin/python3}"
if [[ ! -x "${PYTHON_BIN}" ]]; then
  PYTHON_BIN="$(command -v python3)"
fi

# Strip ROS environment variables so fast tests behave identically locally and on ubuntu-latest.
unset ROS_DOMAIN_ID ROS_LOCALHOST_ONLY ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION AMENT_PREFIX_PATH COLCON_PREFIX_PATH || true

PY_PATHS="${PROJECT_ROOT}:${PROJECT_ROOT}/upload_client"
if [[ -d "${PROJECT_ROOT}/.deps" ]]; then
  PY_PATHS="${PY_PATHS}:${PROJECT_ROOT}/.deps"
fi
export PYTHONPATH="${PY_PATHS}"
export PYTHONDONTWRITEBYTECODE=1
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export HC_LOCAL_STATE_FILE="${HC_LOCAL_STATE_FILE:-off}"

TMP_DIR="$(mktemp -d -t hc-fast-ci-XXXXXX)"
trap 'rm -rf "${TMP_DIR}"' EXIT

read_manifest() {
  local file="$1"
  grep -Ev '^\s*(#|$)' "${file}"
}

echo "[fast-ci] Using Python: $("${PYTHON_BIN}" --version) (${PYTHON_BIN})"

echo "[fast-ci] (1/6) Python syntax check (compileall)..."
"${PYTHON_BIN}" -m compileall -q middleware adapters simulation upload_client tools

echo "[fast-ci] (2/6) Shell syntax check (bash -n)..."
bash -n \
  run.sh \
  install.sh \
  bootstrap_colcon.sh \
  run_generic_controller.sh \
  middleware/start.sh \
  adapters/start.sh \
  tools/build_native.sh \
  tools/packaging/build_deb.sh \
  tools/run_cameras.sh \
  tools/run_motion.sh \
  tools/run_robot_driver.sh \
  tools/setup_lerobot.sh \
  tools/diagnostics/check_shared_capture.sh \
  tools/runtime/common_env.sh \
  tools/runtime/motion_paths.sh \
  tools/runtime/systemd/hc-move-to-slice \
  tools/runtime/systemd/install_slices.sh \
  upload_client/scripts/test-client.sh \
  tools/ci/run_fast_tests.sh \
  tools/ci/run_ros_tests.sh

echo "[fast-ci] (3/6) CI guardrail self-tests..."
"${PYTHON_BIN}" -m unittest discover -s tools/ci -p 'test_*.py' -v

echo "[fast-ci] (4/6) Frontend Node tests (tools/ci/fast_cjs_tests.txt)..."
NODE_BIN="${HC_CI_NODE:-}"
if [[ -z "${NODE_BIN}" ]]; then
  if command -v node >/dev/null 2>&1 && node -e 'process.exit(Number(process.versions.node.split(".")[0]) >= 20 ? 0 : 1)' >/dev/null 2>&1; then
    NODE_BIN="$(command -v node)"
  else
    for candidate in $(ls -d "${HOME}"/.nvm/versions/node/*/bin/node 2>/dev/null | sort -V); do
      if "${candidate}" -e 'process.exit(Number(process.versions.node.split(".")[0]) >= 20 ? 0 : 1)' >/dev/null 2>&1; then
        NODE_BIN="${candidate}"
      fi
    done
    if [[ -z "${NODE_BIN}" ]] && command -v node >/dev/null 2>&1; then
      NODE_BIN="$(command -v node)"
    fi
  fi
fi
if [[ -z "${NODE_PATH:-}" && -d "/tmp/ci-node/node_modules" ]]; then
  export NODE_PATH="/tmp/ci-node/node_modules"
fi
if [[ -n "${NODE_BIN}" ]]; then
  mapfile -t cjs_tests < <(read_manifest tools/ci/fast_cjs_tests.txt)
  "${NODE_BIN}" --test "${cjs_tests[@]}"
else
  echo "[fast-ci] ERROR: node (>=20 with --test) is required to run frontend .cjs tests" >&2
  exit 1
fi

echo "[fast-ci] (5/6) Upload client standalone tests (tools/ci/fast_upload_tests.txt)..."
mapfile -t upload_tests < <(read_manifest tools/ci/fast_upload_tests.txt)
"${PYTHON_BIN}" -m pytest "${upload_tests[@]}" -q --tb=short "--junitxml=${TMP_DIR}/upload.xml"
"${PYTHON_BIN}" tools/ci/metric_gate.py suite --name fast_upload_client --junit "${TMP_DIR}/upload.xml"

echo "[fast-ci] (6/6) Core pure-Python regression suite (tools/ci/fast_python_tests.txt)..."
mapfile -t py_tests < <(read_manifest tools/ci/fast_python_tests.txt)
"${PYTHON_BIN}" -m pytest "${py_tests[@]}" -q --tb=short -rs "--junitxml=${TMP_DIR}/python.xml"
"${PYTHON_BIN}" tools/ci/metric_gate.py suite --name fast_python_core --junit "${TMP_DIR}/python.xml"

echo "[fast-ci] All Phase 1 fast checks passed."
echo "[fast-ci] Note: ROS 2 suites, headless PyBullet hc-smoke, C++17 native builds, Jetson NVENC, Windows client, and real-robot hardware are NOT covered by this fast suite."
