#!/usr/bin/env bash
# Shared runtime path, ROS 2, PYTHONPATH, and process-shutdown helpers for launchers.

hc_init_runtime_paths() {
  local root="$1"
  export HC_TELEOP_DEPS_DIR="${HC_TELEOP_DEPS_DIR:-${root}/.deps}"
  export HC_TELEOP_RUNTIME_DIR="${HC_TELEOP_RUNTIME_DIR:-${root}/runtime}"
  export HC_LEROBOT_VENV="${HC_LEROBOT_VENV:-${root}/.venv-lerobot}"
}

hc_setup_pythonpath() {
  local root="$1"
  hc_init_runtime_paths "${root}"
  export PYTHONUNBUFFERED=1
  export PYTHONPATH="${root}:${root}/upload_client:${HC_TELEOP_DEPS_DIR}${PYTHONPATH:+:${PYTHONPATH}}"
}

hc_configure_rmw() {
  local inherited_rmw="${RMW_IMPLEMENTATION:-}"
  local inherited_cyclone_uri="${CYCLONEDDS_URI:-}"
  if [[ -n "${HC_RMW_IMPLEMENTATION:-}" ]]; then
    export RMW_IMPLEMENTATION="${HC_RMW_IMPLEMENTATION}"
  else
    if [[ -n "${inherited_rmw}" && "${inherited_rmw}" != "rmw_fastrtps_cpp" ]]; then
      echo "[HC] Ignoring inherited RMW_IMPLEMENTATION=${inherited_rmw}; defaulting to rmw_fastrtps_cpp (set HC_RMW_IMPLEMENTATION to override)." >&2
    fi
    export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
  fi

  if [[ "${RMW_IMPLEMENTATION}" != "rmw_cyclonedds_cpp" ]]; then
    unset CYCLONEDDS_URI
  fi

  if [[ -n "${HC_ROS_DOMAIN_ID:-}" ]]; then
    export ROS_DOMAIN_ID="${HC_ROS_DOMAIN_ID}"
  elif [[ -z "${HC_RMW_IMPLEMENTATION:-}" && "${inherited_rmw}" == "rmw_cyclonedds_cpp" && -n "${inherited_cyclone_uri}" && -n "${ROS_DOMAIN_ID:-}" ]]; then
    echo "[HC] Ignoring inherited CycloneDDS ROS_DOMAIN_ID=${ROS_DOMAIN_ID}; using configured domain_id (set HC_ROS_DOMAIN_ID to override)." >&2
    unset ROS_DOMAIN_ID
  fi
}

hc_source_ros_humble() {
  local root="${1:-}"
  local allow_parent="${2:-0}"
  if [[ "${allow_parent}" == "1" && -n "${root}" && -f "${root}/../../setup_hc.bash" ]]; then
    # shellcheck disable=SC1091
    source "${root}/../../setup_hc.bash"
  elif [[ -f /opt/ros/humble/setup.bash ]]; then
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
    set -u
  fi
}

hc_source_motion_setup() {
  local motion_install="${1:-}"
  if [[ -n "${motion_install}" && -f "${motion_install}/setup.bash" ]]; then
    set +u
    # shellcheck disable=SC1091
    source "${motion_install}/setup.bash"
    set -u
  fi
}

hc_resolve_ros_domains() {
  local config_path="$1"
  local domain_values
  domain_values="$(/usr/bin/python3 -m middleware.core.runtime_mode "${config_path}" --shell-values)"
  read -r ROS_DOMAIN_ID HC_HARDWARE_DOMAIN_ID <<< "${domain_values}"
  export ROS_DOMAIN_ID HC_HARDWARE_DOMAIN_ID
}

hc_apply_simulation_domain() {
  if [[ "${HC_RUNTIME_MODE:-simulation}" == simulation ]]; then
    export HC_SIMULATION_DOMAIN_ID="${ROS_DOMAIN_ID}" ROS_LOCALHOST_ONLY=1
  else
    unset HC_SIMULATION_DOMAIN_ID
  fi
}

hc_resolve_profile_vars() {
  local config_path="$1"
  PROFILE_DIR="$(/usr/bin/python3 -m middleware.profile_cli profile-dir --config "${config_path}")"
  ROBOT_CONFIG_ROOT="$(dirname -- "${PROFILE_DIR}")"
  ROBOT_NAME="$(basename -- "${PROFILE_DIR}")"
}

hc_stop_pids() {
  local pid
  for pid in "$@"; do
    [[ -n "${pid}" ]] || continue
    kill -TERM "-${pid}" 2>/dev/null || kill -TERM "${pid}" 2>/dev/null || true
  done
  for pid in "$@"; do
    [[ -n "${pid}" ]] || continue
    wait "${pid}" 2>/dev/null || true
  done
}
