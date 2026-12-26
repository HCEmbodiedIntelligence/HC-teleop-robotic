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
  local raw="${HC_V23_CPU-auto}"
  local trimmed
  trimmed="$(_hc_trim_ws "${raw}")"
  local lower="${trimmed,,}"
  local is_auto=0 cpu=""
  if [[ -z "${lower}" || "${lower}" == "off" || "${lower}" == "none" || "${lower}" == "false" ]]; then
    printf '%s' ""
    return 0
  fi
  if [[ "${lower}" == "auto" ]]; then
    is_auto=1
  elif hc_is_auto_exported_topology_var "HC_V23_CPU" "${raw}" && [[ "${HC_TOPOLOGY_ACTIVE:-0}" != "1" ]]; then
    is_auto=1
  elif _hc_parse_cpu_spec "${lower}" >/dev/null 2>&1; then
    cpu="${lower//[[:space:]]/}"
  else
    is_auto=1
  fi

  if (( is_auto == 1 )) && [[ -r /sys/devices/system/cpu/isolated ]]; then
    local isolated_cpus
    isolated_cpus="$(cat /sys/devices/system/cpu/isolated)"
    if _hc_parse_cpu_spec "${isolated_cpus}" 2>/dev/null | grep -qx '2'; then
      cpu="2"
    fi
  fi

  if [[ -n "${cpu}" ]]; then
    if ! command -v taskset >/dev/null 2>&1; then
      cpu=""
    else
      # Validate target cores are permitted in current affinity (or active launcher support/media pool)
      # and executable by taskset under the current cgroup cpuset.
      if ! /usr/bin/python3 - "${cpu}" "${HC_TOPOLOGY_ACTIVE:-0}" "${HC_SUPPORT_CPUS:-}" "${HC_MEDIA_CPUS:-}" <<'PY'
import os
import sys

spec, topo_active, support_spec, media_spec = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]


def parse_set(raw: str) -> set[int]:
    out: set[int] = set()
    for part in raw.split(","):
        part = part.strip()
        if not part or part.lower() in {"off", "none", "false", "auto"}:
            continue
        if "-" in part:
            a, b = (int(x) for x in part.split("-", 1))
            out.update(range(a, b + 1))
        else:
            out.add(int(part))
    return out


requested = parse_set(spec)
if not requested:
    raise SystemExit(1)
if hasattr(os, "sched_getaffinity"):
    cur_aff = set(os.sched_getaffinity(0))
    eff_online: set[int] = set()
    try:
        from tools.runtime.process_policy import _detect_cgroup_cpuset, _detect_online_cpus

        on = _detect_online_cpus()
        cg = _detect_cgroup_cpuset()
        eff_online = (on & cg) if (on and cg) else (on or cg)
    except Exception:
        eff_online = set()
    support_set = parse_set(support_spec)
    media_set = parse_set(media_spec)
    launcher_masks = set()
    for pool in (support_set, media_set):
        if pool:
            launcher_masks.add(frozenset(pool))
            if eff_online:
                clipped = pool & eff_online
                if clipped:
                    launcher_masks.add(frozenset(clipped))
    can_escape_launcher = topo_active == "1" and frozenset(cur_aff) in launcher_masks
    if can_escape_launcher:
        if eff_online and not (requested <= eff_online):
            raise SystemExit(1)
    elif not (requested <= cur_aff):
        raise SystemExit(1)
raise SystemExit(0)
PY
      then
        cpu=""
      elif ! taskset -c "${cpu}" true >/dev/null 2>&1; then
        cpu=""
      fi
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
  V23_CPU="$(_resolve_v23_cpu)"
  if [[ -x "${MOTION_CPP_BIN}" ]]; then
    # humanoid_motion_control_node internally fences FastDDS threads to HC_SUPPORT_CPUS
    # and pins ONLY its single-threaded real-time executor TID to HC_V23_CPU.
    # When topology is inactive (<min_cores / restricted cgroup) or V23 pinning is disabled,
    # explicitly pass HC_V23_CPU=off and disable auto SCHED_FIFO / support fencing so
    # rt_thread_utils.hpp does not hard-pin CPU 2 or enable RT scheduling on shared cores.
    if [[ -n "${V23_CPU}" ]]; then
      export HC_V23_CPU="${V23_CPU}"
    else
      export HC_V23_CPU="off"
      if [[ -z "${_HC_CALLER_V23_RTPRIO_SET}" ]] || hc_is_auto_exported_topology_var "HC_V23_RTPRIO" "${HC_V23_RTPRIO:-}"; then
        export HC_V23_RTPRIO="0"
      fi
    fi
    if [[ "${HC_TOPOLOGY_ACTIVE:-0}" != "1" ]] && ( [[ -z "${_HC_CALLER_SUPPORT_SET}" ]] || hc_is_auto_exported_topology_var "HC_SUPPORT_CPUS" "${HC_SUPPORT_CPUS:-}" ); then
      export HC_SUPPORT_CPUS="off"
    fi
    exec "${CONTROLLER_COMMAND[@]}"
  fi
  _slice_managed="${HC_SYSTEMD_SLICE_MANAGED:-0}"
  if [[ -n "${V23_CPU}" && "${_slice_managed,,}" != "1" && "${_slice_managed,,}" != "true" && "${_slice_managed,,}" != "yes" ]]; then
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
_slice_managed="${HC_SYSTEMD_SLICE_MANAGED:-0}"
if [[ -n "${V23_CPU}" && "${_slice_managed,,}" != "1" && "${_slice_managed,,}" != "true" && "${_slice_managed,,}" != "yes" ]]; then
  exec taskset -c "${V23_CPU}" "${CONTROLLER_COMMAND[@]}"
fi
exec "${CONTROLLER_COMMAND[@]}"
