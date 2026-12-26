#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="${SCRIPT_DIR}"
source "${PROJECT_ROOT}/tools/runtime/common_env.sh"
hc_init_runtime_paths "${PROJECT_ROOT}"
source "${PROJECT_ROOT}/tools/runtime/motion_paths.sh"
CONTROLLER_PREFIX="${HC_CONTROLLER_PREFIX:-${HOME}/miniconda3/envs/hc-teleop-controller}"
MIDDLEWARE_CONFIG="${HC_MIDDLEWARE_CONFIG:-${SCRIPT_DIR}/middleware/config.yaml}"
export PYTHONPATH="${SCRIPT_DIR}${PYTHONPATH:+:${PYTHONPATH}}"
ROBOT_CONFIG_ROOT="${HC_ROBOT_CONFIG_ROOT:-$(/usr/bin/python3 -m middleware.profile_cli root --config "${MIDDLEWARE_CONFIG}")}"
ROBOT_NAME="${HC_ROBOT_NAME:-$(/usr/bin/python3 -m middleware.profile_cli active --config "${MIDDLEWARE_CONFIG}")}"
V23_DIR="${SCRIPT_DIR}/adapters/v23"
MOTION_INSTALL="${HC_MOTION_INSTALL:-${PROJECT_ROOT}/install_motion}"
MOTION_CPP_BIN="${HC_MOTION_CPP_BIN:-${MOTION_INSTALL}/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node}"
V23_CPP_BIN="${V23_DIR}/cpp/build/controller_v2_3_ros2_cpp"
USE_V23_CPP="${HC_V23_CPP:-1}"
MODE="${1:---check}"

CONFIG_V23="${HC_CONTROLLER_CONFIG:-${ROBOT_CONFIG_ROOT}/${ROBOT_NAME}/controller_v23.yml}"
if [[ "${MODE}" != "--check" && ! -f "${CONFIG_V23}" ]]; then
  echo "Reconstructed controller YAML not found: ${CONFIG_V23}" >&2
  exit 2
fi

hc_configure_rmw
hc_source_ros_humble "${PROJECT_ROOT}" 0

_resolve_v23_cpu() {
  local cpu="${HC_V23_CPU-auto}"
  local lower="${cpu//[[:space:]]/}"
  lower="${lower,,}"
  if [[ -z "${lower}" || "${lower}" == "auto" || "${lower}" == "off" || "${lower}" == "none" || "${lower}" == "false" ]]; then
    cpu=""
  elif ! _hc_parse_cpu_spec "${lower}" >/dev/null 2>&1; then
    cpu=""
  else
    cpu="${lower}"
  fi
  if [[ -z "${HC_V23_CPU+x}" && -r /sys/devices/system/cpu/isolated ]]; then
    local isolated_cpus
    isolated_cpus="$(cat /sys/devices/system/cpu/isolated)"
    if /usr/bin/python3 - "${isolated_cpus}" <<'PY'
import sys

value = sys.argv[1]
cpus = set()
for part in value.split(','):
    part = part.strip()
    if not part:
        continue
    if '-' in part:
        start, end = (int(item) for item in part.split('-', 1))
        cpus.update(range(start, end + 1))
    else:
        cpus.add(int(part))
raise SystemExit(0 if 2 in cpus else 1)
PY
    then
      cpu=2
    fi
  fi
  printf '%s' "${cpu}"
}

if [[ "${USE_V23_CPP}" != "0" && ( -x "${MOTION_CPP_BIN}" || -x "${V23_CPP_BIN}" ) ]]; then
  if [[ -x "${MOTION_CPP_BIN}" ]]; then
    hc_source_motion_setup "${MOTION_INSTALL}"
  fi
  if [[ -x "${MOTION_CPP_BIN}" ]]; then
    CONTROLLER_COMMAND=("${MOTION_CPP_BIN}" --v23-config "${CONFIG_V23}")
  else
    CONTROLLER_COMMAND=("${V23_CPP_BIN}" "${CONFIG_V23}")
  fi
  if [[ "${MODE}" == "--check" ]]; then
    echo "controller environment ready (C++17 Pinocchio): binary=${CONTROLLER_COMMAND[0]}, reconstructed_v23=cpp"
    exit 0
  fi
  if [[ -x "${MOTION_CPP_BIN}" ]]; then
    # humanoid_motion_control_node internally fences FastDDS threads to HC_SUPPORT_CPUS (4-5)
    # and pins ONLY its single-threaded real-time executor TID to HC_V23_CPU (CPU 2).
    exec "${CONTROLLER_COMMAND[@]}"
  fi
  V23_CPU="$(_resolve_v23_cpu)"
  if [[ -n "${V23_CPU}" ]]; then
    exec taskset -c "${V23_CPU}" "${CONTROLLER_COMMAND[@]}"
  fi
  exec "${CONTROLLER_COMMAND[@]}"
fi

if [[ ! -x "${CONTROLLER_PREFIX}/bin/python" ]]; then
  if [[ "${MODE}" != "--check" ]]; then
    echo "Generic controller environment not found: ${CONTROLLER_PREFIX}" >&2
    echo "Run through adapters/start.sh to use its validated system fallback." >&2
    exit 2
  fi
  export PYTHONPATH="${HC_TELEOP_DEPS_DIR}:${V23_DIR}/src:${PYTHONPATH:-}"
  /usr/bin/python3 - <<'PY'
import numpy
import pinocchio
import rclpy
import yaml
from controller_v2_3 import ControllerV23
print(
    "controller environment ready (system fallback): "
    f"pinocchio={pinocchio.__version__}, numpy={numpy.__version__}, "
    f"rclpy={rclpy.__file__}, reconstructed_v23=ready"
)
PY
  exit 0
fi

# ROS installs another Pinocchio on PYTHONPATH. The copied solver requires the
# Conda build because it includes pinocchio.casadi, so keep this path first.
export PYTHONPATH="${CONTROLLER_PREFIX}/lib/python3.10/site-packages${PYTHONPATH:+:${PYTHONPATH}}"
export LD_LIBRARY_PATH="${CONTROLLER_PREFIX}/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
export PYTHONDONTWRITEBYTECODE=1

if [[ "${MODE}" == "--check" ]]; then
  PYTHONPATH="${V23_DIR}/src:${PYTHONPATH}" "${CONTROLLER_PREFIX}/bin/python" - <<'PY'
import casadi
import pinocchio
import rclpy
from pinocchio import casadi as pinocchio_casadi
from controller_v2_3 import ControllerV23
print(
    "controller environment ready: "
    f"pinocchio={pinocchio.__version__}, casadi={casadi.__version__}, "
    f"rclpy={rclpy.__file__}, reconstructed_v23=ready"
)
PY
  exit 0
fi

CONTROLLER_COMMAND=(
  "${CONTROLLER_PREFIX}/bin/python" -u
  "${V23_DIR}/script/control_v2_3_ros2.py"
  "${CONFIG_V23}"
)

# X1 reserves CPUs 1-3 with isolcpus/nohz_full.  Keep the 100 Hz solver away
# from camera, dashboard and desktop scheduling jitter when CPU 2 is part of
# that reserved set. Other machines retain the scheduler's normal placement.
# Set HC_V23_CPU to a CPU number to override, or to an empty value to disable.
V23_CPU="$(_resolve_v23_cpu)"
if [[ -n "${V23_CPU}" ]]; then
  exec taskset -c "${V23_CPU}" "${CONTROLLER_COMMAND[@]}"
fi
exec "${CONTROLLER_COMMAND[@]}"
