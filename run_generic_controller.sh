#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="${SCRIPT_DIR}"
_HC_CALLER_V23_SET="${HC_V23_CPU+1}"
_HC_CALLER_V23_RAW="${HC_V23_CPU-}"
_HC_CALLER_V23_RTPRIO_SET="${HC_V23_RTPRIO+1}"
_HC_CALLER_SUPPORT_SET="${HC_SUPPORT_CPUS+1}"
source "${PROJECT_ROOT}/tools/runtime/common_env.sh"
hc_init_runtime_paths "${PROJECT_ROOT}"
hc_load_cpu_topology "${PROJECT_ROOT}"
if [[ "${_HC_CALLER_V23_SET}" == "1" && -z "${_HC_CALLER_V23_RAW//[[:space:]]/}" ]]; then
  export HC_V23_CPU="off"
fi
source "${PROJECT_ROOT}/tools/runtime/motion_paths.sh"
CONTROLLER_PREFIX="${HC_CONTROLLER_PREFIX:-${HOME:+${HOME}/miniconda3/envs/hc-teleop-controller}}"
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
  # CPU isolation is enforced solely by systemd slices (`hc-rt.slice`); never taskset in user space.
  printf '%s' ""
}

_in_hc_rt_slice() {
  local cg_file="${_HC_PROC_CGROUP_FILE:-/proc/self/cgroup}"
  [[ -r "${cg_file}" ]] || return 1
  local cg_path=""
  if declare -F _hc_cgroup_primary_path >/dev/null 2>&1; then
    cg_path="$(_hc_cgroup_primary_path "${cg_file}" 2>/dev/null || true)"
  else
    cg_path="$(awk -F: '$1=="0" && $2=="" {print $3; found=1; exit} END{if(!found) exit 1}' "${cg_file}" 2>/dev/null || true)"
    [[ -n "${cg_path}" ]] || cg_path="$(awk -F: '$2=="name=systemd" {print $3; exit}' "${cg_file}" 2>/dev/null || true)"
    [[ -n "${cg_path}" ]] || cg_path="$(cat "${cg_file}" 2>/dev/null || true)"
  fi
  [[ -n "${cg_path}" && "${cg_path}" =~ (^|/)hc-rt\.slice(/|$) ]]
}

_hc_rt_slice_is_isolated() {
  _in_hc_rt_slice || return 1
  [[ "${HC_TOPOLOGY_ACTIVE:-0}" == "1" ]] || return 1
  local online_file="${_HC_CPU_ONLINE_FILE:-/sys/devices/system/cpu/online}"
  local status_file="${_HC_PROC_STATUS_FILE:-/proc/self/status}"
  local cg_root="${_HC_CGROUP_ROOT:-/sys/fs/cgroup}"
  local allowed_list online_list cg_eff cg_pinned
  allowed_list="$(awk '/^Cpus_allowed_list:/{print $2; exit}' "${status_file}" 2>/dev/null || true)"
  online_list="$(cat "${online_file}" 2>/dev/null | tr -d '[:space:]' || true)"
  if [[ -z "${allowed_list}" || -z "${online_list}" ]]; then
    return 1
  fi
  if [[ "${allowed_list}" == "${online_list}" ]]; then
    # Unpinned / --allow-degraded hc-rt.slice spans all host CPUs -> refuse SCHED_FIFO on shared cores.
    return 1
  fi
  if [[ -r "${cg_root}/hc-rt.slice/cpuset.cpus" ]]; then
    cg_pinned="$(cat "${cg_root}/hc-rt.slice/cpuset.cpus" 2>/dev/null | tr -d '[:space:]' || true)"
    if [[ -z "${cg_pinned}" ]]; then
      # Unpinned / --allow-degraded cgroup v2 slice has empty cpuset.cpus even inside container cpusets.
      return 1
    fi
  fi
  if [[ -r "${cg_root}/hc-rt.slice/cpuset.cpus.effective" ]]; then
    cg_eff="$(cat "${cg_root}/hc-rt.slice/cpuset.cpus.effective" 2>/dev/null | tr -d '[:space:]' || true)"
    if [[ -n "${cg_eff}" && ( "${cg_eff}" == "${online_list}" || "${cg_eff}" =~ (^|,)0($|,|-) ) ]]; then
      return 1
    fi
  fi
  # hc-rt.slice never includes CPU 0 (OS/IRQ housekeeping); reject isolcpus fallback masks like 0,4-11.
  if [[ "${allowed_list}" =~ (^|,)0($|,|-) ]]; then
    return 1
  fi
  return 0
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
    # Enter `hc-rt.slice` BEFORE reading Cpus_allowed_list or checking _in_hc_rt_slice
    # so standalone launches also receive kernel CPU isolation and SCHED_FIFO.
    hc_enter_systemd_slice "hc-rt.slice" "$$" "hc-v23-solver" || true
    if [[ "${HC_TOPOLOGY_ACTIVE:-0}" != "1" ]] && _in_hc_rt_slice; then
      hc_load_cpu_topology "${PROJECT_ROOT}"
    fi
    # Disable user-space thread pinning inside humanoid_motion_control_node so
    # kernel systemd slices (`hc-rt.slice`) remain the single source of CPU isolation.
    # Pass the exact inherited Cpus_allowed_list to HC_SUPPORT_CPUS so rt_thread_utils.hpp
    # preserves the current slice mask instead of falling back to hardcoded {4, 5}.
    export HC_V23_CPU="off"
    _inherited_cpus="$(awk '/^Cpus_allowed_list:/{print $2; exit}' "${_HC_PROC_STATUS_FILE:-/proc/self/status}" 2>/dev/null || true)"
    export HC_SUPPORT_CPUS="${_inherited_cpus:-off}"
    if ! _hc_rt_slice_is_isolated && ( [[ -z "${_HC_CALLER_V23_RTPRIO_SET}" ]] || hc_is_auto_exported_topology_var "HC_V23_RTPRIO" "${HC_V23_RTPRIO:-}" ); then
      export HC_V23_RTPRIO="0"
    fi
    exec "${CONTROLLER_COMMAND[@]}"
  fi
  hc_enter_systemd_slice "hc-rt.slice" "$$" "hc-v23-solver" || true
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

# Enter `hc-rt.slice` via systemd cgroup v2; never taskset in user space.
hc_enter_systemd_slice "hc-rt.slice" "$$" "hc-v23-solver" || true
exec "${CONTROLLER_COMMAND[@]}"
