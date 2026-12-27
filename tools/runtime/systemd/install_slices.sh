#!/usr/bin/env bash
# Render or install Linux systemd cgroup v2 slices from tools/runtime/cpu_topology.env
# (or runtime/cpu_topology.local.env) so the kernel enforces CPU isolation with zero
# user-space /proc polling overhead.
#
# Usage:
#   ./tools/runtime/systemd/install_slices.sh --dry-run
#   ./tools/runtime/systemd/install_slices.sh --render-dir /tmp/hc-slices
#   sudo ./tools/runtime/systemd/install_slices.sh --apply [--fence-system]
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../../.." && pwd)"
PYTHON_BIN="${HC_CI_PYTHON:-/usr/bin/python3}"
if [[ ! -x "${PYTHON_BIN}" ]]; then
  PYTHON_BIN="$(command -v python3)"
fi

MODE="dry-run"
RENDER_DIR=""
FENCE_SYSTEM=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      MODE="dry-run"; shift ;;
    --render-dir)
      [[ $# -ge 2 ]] || { echo "ERROR: --render-dir requires a directory" >&2; exit 2; }
      MODE="render"; RENDER_DIR="$2"; shift 2 ;;
    --apply)
      MODE="apply"; shift ;;
    --fence-system)
      FENCE_SYSTEM=1; shift ;;
    -h|--help)
      sed -n '2,12p' "${BASH_SOURCE[0]}"
      exit 0 ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2 ;;
  esac
done

export PYTHONPATH="${PROJECT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"

if [[ "${MODE}" == "dry-run" ]]; then
  "${PYTHON_BIN}" - "${PROJECT_ROOT}" <<'PY'
import sys
from pathlib import Path
from tools.runtime.process_policy import render_systemd_slice_units

units = render_systemd_slice_units(repo_root=Path(sys.argv[1]))
for name, body in sorted(units.items()):
    print(f"=== {name} ===")
    print(body.rstrip())
    print()
PY
  exit 0
fi

TARGET_DIR="${RENDER_DIR:-/etc/systemd/system}"
if [[ "${MODE}" == "apply" && "${EUID}" -ne 0 ]]; then
  echo "ERROR: --apply requires root privileges (use sudo or --render-dir)" >&2
  exit 1
fi

mkdir -p "${TARGET_DIR}"
"${PYTHON_BIN}" - "${PROJECT_ROOT}" "${TARGET_DIR}" <<'PY'
import sys
from pathlib import Path
from tools.runtime.process_policy import render_systemd_slice_units

repo_root = Path(sys.argv[1])
target_dir = Path(sys.argv[2])
units = render_systemd_slice_units(repo_root=repo_root)
for name, body in sorted(units.items()):
    dest = target_dir / name
    dest.write_text(body, encoding="utf-8")
    print(f"Wrote {dest}")
PY

if [[ "${MODE}" == "apply" ]]; then
  if command -v systemctl >/dev/null 2>&1; then
    systemctl daemon-reload
    echo "Reloaded systemd daemon."
    if [[ "${FENCE_SYSTEM}" -eq 1 ]]; then
      SAFE_CPUS="$("${PYTHON_BIN}" - "${PROJECT_ROOT}" <<'PY'
import sys
from pathlib import Path
from tools.runtime.cpu_topology import format_cpu_set, load_cpu_topology

topo = load_cpu_topology(Path(sys.argv[1]), prefer_mode_specific=True)
print(format_cpu_set(topo.safe_system_cpus))
PY
)"
      if [[ -n "${SAFE_CPUS}" ]]; then
        systemctl set-property --runtime user.slice system.slice "AllowedCPUs=${SAFE_CPUS}"
        echo "Applied runtime AllowedCPUs=${SAFE_CPUS} to user.slice and system.slice."
      fi
    fi
  else
    echo "WARNING: systemctl not found; slice files written to ${TARGET_DIR} only." >&2
  fi
fi
