#!/usr/bin/env bash
# Motion only; does not start a driver, camera, VR receiver or middleware.
set -euo pipefail
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  echo 'Usage: ./tools/run_motion.sh [ROS launch arguments, e.g. urdf_file:=...]'
  echo 'Use --profile adapters/robots/x1 or the effective HC_ROBOT_NAME/config.yaml selection.'
  echo 'Generates checked runtime parameters; starts Motion only, never hardware.'
  exit 0
fi
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
_HC_CALLER_V23_RTPRIO_SET="${HC_V23_RTPRIO+1}"
source "${PROJECT_ROOT}/tools/runtime/common_env.sh"
hc_init_runtime_paths "${PROJECT_ROOT}"
hc_load_cpu_topology "${PROJECT_ROOT}"
source "${PROJECT_ROOT}/tools/runtime/motion_paths.sh"
MOTION_INSTALL="${HC_MOTION_INSTALL:-${PROJECT_ROOT}/install_motion}"
[[ -f "${MOTION_INSTALL}/setup.bash" ]] || { echo 'Run ./bootstrap_colcon.sh build first.' >&2; exit 2; }
set +u
source /opt/ros/humble/setup.bash
source "${MOTION_INSTALL}/setup.bash"
set -u
export PATH="/usr/bin:${PATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-14}"
# The unified SDK runtime verifies its own pinned dependency provenance.
ARGS=()
if [[ "${1:-}" == --profile ]]; then
  [[ $# -ge 2 ]] || { echo '--profile requires a profile directory' >&2; exit 2; }
  PROFILE="$(cd -- "$2" && pwd)"; shift 2
else
  PROFILE="$(/usr/bin/python3 "${PROJECT_ROOT}/middleware/profile_cli.py" profile-dir)"
fi
_OWNED_RUNTIME_DIR=""
if [[ -n "${HC_ROBOT_API_RUNTIME_DIR:-}" ]]; then
  RUNTIME_DIR="${HC_ROBOT_API_RUNTIME_DIR}"
  mkdir -p "${RUNTIME_DIR}"
else
  RUNTIME_DIR="$(mktemp -d /tmp/hc-robot-api.XXXXXX)"
  _OWNED_RUNTIME_DIR="${RUNTIME_DIR}"
fi
_cleanup_motion_runtime() {
  if [[ -n "${_OWNED_RUNTIME_DIR}" && -d "${_OWNED_RUNTIME_DIR}" ]]; then
    rm -rf -- "${_OWNED_RUNTIME_DIR}"
  fi
}
trap _cleanup_motion_runtime EXIT

/usr/bin/python3 "${PROJECT_ROOT}/middleware/profile_cli.py" generate --profile "${PROFILE}" --output "${RUNTIME_DIR}" >&2
URDF="$(/usr/bin/python3 -c 'import sys,yaml; from pathlib import Path; p=Path(sys.argv[1]); print((p/yaml.safe_load((p/"arm_teleop.yaml").read_text())["robot"]["urdf_path"]).resolve())' "${PROFILE}")"

# Generate a node-level wrapper so ONLY humanoid_motion_control_node enters hc-rt.slice
# (keeping the Python `ros2 launch` supervisor tree out of real-time cores).
NODE_WRAPPER="${RUNTIME_DIR}/enter_rt_slice.sh"
cat > "${NODE_WRAPPER}" <<EOF
#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT=${PROJECT_ROOT@Q}
_HC_CALLER_V23_RTPRIO_SET=${_HC_CALLER_V23_RTPRIO_SET@Q}
source "\${PROJECT_ROOT}/tools/runtime/common_env.sh"

_motion_in_hc_rt_slice() {
  local cg_file="\${_HC_PROC_CGROUP_FILE:-/proc/self/cgroup}"
  [[ -r "\${cg_file}" ]] || return 1
  local cg_path=""
  if declare -F _hc_cgroup_primary_path >/dev/null 2>&1; then
    cg_path="\$(_hc_cgroup_primary_path "\${cg_file}" 2>/dev/null || true)"
  else
    cg_path="\$(awk -F: '\$1=="0" && \$2=="" {print \$3; found=1; exit} END{if(!found) exit 1}' "\${cg_file}" 2>/dev/null || true)"
    [[ -n "\${cg_path}" ]] || cg_path="\$(awk -F: '\$2=="name=systemd" {print \$3; exit}' "\${cg_file}" 2>/dev/null || true)"
    [[ -n "\${cg_path}" ]] || cg_path="\$(cat "\${cg_file}" 2>/dev/null || true)"
  fi
  [[ -n "\${cg_path}" && "\${cg_path}" =~ (^|/)hc-rt\.slice(/|\$) ]]
}

_motion_in_isolated_rt_slice() {
  _motion_in_hc_rt_slice || return 1
  [[ "\${HC_TOPOLOGY_ACTIVE:-0}" == "1" ]] || return 1
  local online_file="\${_HC_CPU_ONLINE_FILE:-/sys/devices/system/cpu/online}"
  local status_file="\${_HC_PROC_STATUS_FILE:-/proc/self/status}"
  local cg_root="\${_HC_CGROUP_ROOT:-/sys/fs/cgroup}"
  local allowed_list online_list cg_eff cg_pinned
  allowed_list="\$(awk '/^Cpus_allowed_list:/{print \$2; exit}' "\${status_file}" 2>/dev/null || true)"
  online_list="\$(cat "\${online_file}" 2>/dev/null | tr -d '[:space:]' || true)"
  [[ -n "\${allowed_list}" && -n "\${online_list}" ]] || return 1
  [[ "\${allowed_list}" != "\${online_list}" ]] || return 1
  if [[ -r "\${cg_root}/hc-rt.slice/cpuset.cpus" ]]; then
    cg_pinned="\$(cat "\${cg_root}/hc-rt.slice/cpuset.cpus" 2>/dev/null | tr -d '[:space:]' || true)"
    [[ -n "\${cg_pinned}" ]] || return 1
  fi
  if [[ -r "\${cg_root}/hc-rt.slice/cpuset.cpus.effective" ]]; then
    cg_eff="\$(cat "\${cg_root}/hc-rt.slice/cpuset.cpus.effective" 2>/dev/null | tr -d '[:space:]' || true)"
    [[ -z "\${cg_eff}" || ( "\${cg_eff}" != "\${online_list}" && ! "\${cg_eff}" =~ (^|,)0(\$|,|-) ) ]] || return 1
  fi
  [[ ! "\${allowed_list}" =~ (^|,)0(\$|,|-) ]] || return 1
  return 0
}

hc_enter_systemd_slice "hc-rt.slice" "\$\$" "hc-motion-solver" || true
if [[ "\${HC_TOPOLOGY_ACTIVE:-0}" != "1" ]] && _motion_in_hc_rt_slice; then
  hc_load_cpu_topology "\${PROJECT_ROOT}"
fi
_motion_slice_isolated=0
if _motion_in_isolated_rt_slice; then
  _motion_slice_isolated=1
elif [[ -z "\${_HC_CALLER_V23_RTPRIO_SET}" ]] || hc_is_auto_exported_topology_var "HC_V23_RTPRIO" "\${HC_V23_RTPRIO:-}"; then
  export HC_V23_RTPRIO="0"
fi
hc_configure_rt_slice_v23_cpus "\${_motion_slice_isolated}"
exec "\$@"
EOF
chmod 0755 "${NODE_WRAPPER}"

ARGS=("params_file:=${RUNTIME_DIR}/motion.yaml" "channel_config_file:=${RUNTIME_DIR}/channels.yaml"
      "sdk_config_file:=${RUNTIME_DIR}/sdk.yaml" "tool_config_file:=${PROFILE}/motion/tools.yaml" "urdf_file:=${URDF}"
      "robot_api_file:=${RUNTIME_DIR}/robot_api.resolved.yaml" "joint_state_endpoint:=/internal/robot/joint_states"
      "node_prefix:=${NODE_WRAPPER}")

if [[ -z "${_OWNED_RUNTIME_DIR}" ]]; then
  exec ros2 launch "${PROJECT_ROOT}/tools/motion.launch.py" "${ARGS[@]}" "$@"
fi

_LAUNCH_PID=""
_forward_motion_sig() {
  if [[ -n "${_LAUNCH_PID}" ]] && kill -0 "${_LAUNCH_PID}" 2>/dev/null; then
    kill -TERM "${_LAUNCH_PID}" 2>/dev/null || true
  fi
}
trap '_forward_motion_sig' INT TERM
ros2 launch "${PROJECT_ROOT}/tools/motion.launch.py" "${ARGS[@]}" "$@" &
_LAUNCH_PID=$!
# A trapped signal interrupts wait before launch has reaped its nodes.
while true; do
  _rc=0
  wait "${_LAUNCH_PID}" || _rc=$?
  kill -0 "${_LAUNCH_PID}" 2>/dev/null || break
done
exit "${_rc}"
