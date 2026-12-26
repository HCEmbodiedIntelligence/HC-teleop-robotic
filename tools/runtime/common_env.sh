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

hc_find_cpu_topology_file() {
  local root="${1:-}"
  local cand
  for cand in \
    "${HC_CPU_TOPOLOGY_FILE:-}" \
    "/etc/hc-robot/cpu_topology.env" \
    "${HOME}/.config/hc-robot/cpu_topology.env" \
    "${root:+$root/runtime/cpu_topology.local.env}" \
    "${root:+$root/tools/runtime/cpu_topology.env}" \
    "${root:+$root/../HC-teleop-robotic/tools/runtime/cpu_topology.env}" \
    "/home/niic/HC-teleop-robotic/tools/runtime/cpu_topology.env"; do
    if [[ -n "${cand}" && -f "${cand}" ]]; then
      printf '%s' "${cand}"
      return 0
    fi
  done
  return 1
}

hc_load_cpu_topology() {
  local root="${1:-}"
  local _managed_vars=(
    HC_SUPPORT_CPUS HC_X1_SUPPORT_CPUS
    HC_MEDIA_CPUS HC_X1_MEDIA_CPUS
    HC_RECORDING_CPUS HC_DATASET_CPUS
    HC_V23_CPU HC_CONTROL_CPU
    HC_MARVIN_RT_CPU HC_RT_EXCLUSIVE_CPUS
    HC_X1L_ECAT_CPU HC_X1L_MARVIN_RT_CPU HC_X1L_RT_EXCLUSIVE_CPUS HC_X1L_SUPPORT_CPUS
    HC_STD_MARVIN_RT_CPU HC_STD_RT_EXCLUSIVE_CPUS HC_STD_SUPPORT_CPUS
    HC_FENCE_DAEMON_CPU HC_SAFE_SYSTEM_CPUS
    HC_TOPOLOGY_MIN_CORES
    HC_V23_NICE HC_V23_RTPRIO
    HC_CONTROL_NICE HC_CONTROL_RTPRIO
    HC_MARVIN_NICE HC_MARVIN_RTPRIO
    HC_CAMERA_NICE HC_X1_CAMERA_NICE
    HC_WEBRTC_NICE HC_RECORDING_NICE
    HC_VIDEO_ENCODE_THREADS HC_DEPTH_ENCODE_THREADS
  )
  # On nested re-entry (e.g. run.sh -> middleware/start.sh or adapters/start.sh), strip every
  # variable whose current value still matches the parent's auto-derived export so updated
  # topology files (e.g. runtime/cpu_topology.local.env) and EtherCAT transitions take effect,
  # while genuine caller overrides remain intact.
  if [[ -n "${HC_TOPOLOGY_AUTO_EXPORTS:-}" ]]; then
    local _k="" _v=""
    while IFS='=' read -r _k _v; do
      [[ -z "${_k}" ]] && continue
      if [[ "${!_k-__MISSING__}" == "${_v}" ]]; then
        unset "${_k}"
      fi
    done <<< "${HC_TOPOLOGY_AUTO_EXPORTS}"
  fi

  local -A _is_user_override=()
  local _vname=""
  for _vname in "${_managed_vars[@]}"; do
    if [[ -n "${!_vname+x}" ]]; then
      _is_user_override["${_vname}"]=1
    fi
  done

  # Preserve any explicit caller overrides passed via environment before sourcing defaults
  local _ov_support="${HC_SUPPORT_CPUS-__UNSET__}"
  local _ov_x1_support="${HC_X1_SUPPORT_CPUS-__UNSET__}"
  local _ov_media="${HC_MEDIA_CPUS-__UNSET__}"
  local _ov_x1_media="${HC_X1_MEDIA_CPUS-__UNSET__}"
  local _ov_rec_cpus="${HC_RECORDING_CPUS-__UNSET__}"
  local _ov_dataset="${HC_DATASET_CPUS-__UNSET__}"
  local _ov_v23_cpu="${HC_V23_CPU-__UNSET__}"
  local _ov_ctrl_cpu="${HC_CONTROL_CPU-__UNSET__}"
  local _ov_marvin_cpu="${HC_MARVIN_RT_CPU-__UNSET__}"
  local _ov_rt_excl="${HC_RT_EXCLUSIVE_CPUS-__UNSET__}"
  local _ov_x1l_marvin="${HC_X1L_MARVIN_RT_CPU-__UNSET__}"
  local _ov_x1l_rt_excl="${HC_X1L_RT_EXCLUSIVE_CPUS-__UNSET__}"
  local _ov_x1l_support="${HC_X1L_SUPPORT_CPUS-__UNSET__}"
  local _ov_std_marvin="${HC_STD_MARVIN_RT_CPU-__UNSET__}"
  local _ov_std_rt_excl="${HC_STD_RT_EXCLUSIVE_CPUS-__UNSET__}"
  local _ov_std_support="${HC_STD_SUPPORT_CPUS-__UNSET__}"
  local _ov_fence_cpu="${HC_FENCE_DAEMON_CPU-__UNSET__}"
  local _ov_safe_sys="${HC_SAFE_SYSTEM_CPUS-__UNSET__}"
  local _ov_v23_nice="${HC_V23_NICE-__UNSET__}"
  local _ov_v23_rt="${HC_V23_RTPRIO-__UNSET__}"
  local _ov_ctrl_nice="${HC_CONTROL_NICE-__UNSET__}"
  local _ov_ctrl_rt="${HC_CONTROL_RTPRIO-__UNSET__}"
  local _ov_marvin_nice="${HC_MARVIN_NICE-__UNSET__}"
  local _ov_marvin_rt="${HC_MARVIN_RTPRIO-__UNSET__}"
  local _ov_cam_nice="${HC_CAMERA_NICE-__UNSET__}"
  local _ov_x1_cam_nice="${HC_X1_CAMERA_NICE-__UNSET__}"
  local _ov_webrtc_nice="${HC_WEBRTC_NICE-__UNSET__}"
  local _ov_rec_nice="${HC_RECORDING_NICE-__UNSET__}"
  local _ov_min_cores="${HC_TOPOLOGY_MIN_CORES-__UNSET__}"
  local _ov_x1l_ecat="${HC_X1L_ECAT_CPU-__UNSET__}"
  local _ov_vid_threads="${HC_VIDEO_ENCODE_THREADS-__UNSET__}"
  local _ov_dep_threads="${HC_DEPTH_ENCODE_THREADS-__UNSET__}"

  local topo_file=""
  if topo_file="$(hc_find_cpu_topology_file "${root}")"; then
    # shellcheck disable=SC1090
    source "${topo_file}"
    export HC_CPU_TOPOLOGY_RESOLVED="${topo_file}"
  fi
  [[ "${_ov_x1l_marvin}" != "__UNSET__" ]] && HC_X1L_MARVIN_RT_CPU="${_ov_x1l_marvin}"
  [[ "${_ov_x1l_rt_excl}" != "__UNSET__" ]] && HC_X1L_RT_EXCLUSIVE_CPUS="${_ov_x1l_rt_excl}"
  [[ "${_ov_x1l_support}" != "__UNSET__" ]] && HC_X1L_SUPPORT_CPUS="${_ov_x1l_support}"
  [[ "${_ov_std_marvin}" != "__UNSET__" ]] && HC_STD_MARVIN_RT_CPU="${_ov_std_marvin}"
  [[ "${_ov_std_rt_excl}" != "__UNSET__" ]] && HC_STD_RT_EXCLUSIVE_CPUS="${_ov_std_rt_excl}"
  [[ "${_ov_std_support}" != "__UNSET__" ]] && HC_STD_SUPPORT_CPUS="${_ov_std_support}"

  local has_ecat=0
  local ecat_raw="${HC_HAS_ETHERCAT_MASTER:-auto}"
  ecat_raw="${ecat_raw,,}"
  if [[ "${ecat_raw}" == "1" || "${ecat_raw}" == "true" || "${ecat_raw}" == "yes" || "${ecat_raw}" == "on" ]]; then
    has_ecat=1
  elif [[ "${ecat_raw}" == "0" || "${ecat_raw}" == "false" || "${ecat_raw}" == "no" || "${ecat_raw}" == "off" ]]; then
    has_ecat=0
  elif pgrep -f "[j]oint_driver_redis|(^|/)[t]est_redis([[:space:]]|$)" >/dev/null 2>&1; then
    has_ecat=1
  fi

  local explicit_generic=0
  if [[ "${_ov_marvin_cpu}" != "__UNSET__" || "${_ov_rt_excl}" != "__UNSET__" || "${_ov_support}" != "__UNSET__" || "${_ov_x1_support}" != "__UNSET__" ]]; then
    explicit_generic=1
  fi
  export HC_TOPOLOGY_EXPLICIT_GENERIC="${explicit_generic}"
  if [[ "${has_ecat}" -eq 1 ]]; then
    export HC_TOPOLOGY_DERIVED_MODE="x1l"
  else
    export HC_TOPOLOGY_DERIVED_MODE="std"
  fi

  local def_marvin def_support def_rt_excl
  if [[ "${has_ecat}" -eq 1 ]]; then
    def_marvin="${HC_X1L_MARVIN_RT_CPU:-4}"
    def_support="${HC_X1L_SUPPORT_CPUS:-5-6}"
    def_rt_excl="${HC_X1L_RT_EXCLUSIVE_CPUS:-1-4}"
  else
    def_marvin="${HC_STD_MARVIN_RT_CPU:-1}"
    def_support="${HC_STD_SUPPORT_CPUS:-4-6}"
    def_rt_excl="${HC_STD_RT_EXCLUSIVE_CPUS:-1-3}"
  fi

  [[ "${_ov_v23_cpu}" != "__UNSET__" ]] && HC_V23_CPU="${_ov_v23_cpu}" || HC_V23_CPU="${HC_V23_CPU:-2}"
  [[ "${_ov_ctrl_cpu}" != "__UNSET__" ]] && HC_CONTROL_CPU="${_ov_ctrl_cpu}" || HC_CONTROL_CPU="${HC_CONTROL_CPU:-3}"
  [[ "${_ov_marvin_cpu}" != "__UNSET__" ]] && HC_MARVIN_RT_CPU="${_ov_marvin_cpu}" || HC_MARVIN_RT_CPU="${def_marvin}"
  [[ "${_ov_rt_excl}" != "__UNSET__" ]] && HC_RT_EXCLUSIVE_CPUS="${_ov_rt_excl}" || HC_RT_EXCLUSIVE_CPUS="${def_rt_excl}"

  if [[ "${_ov_support}" != "__UNSET__" ]]; then
    HC_SUPPORT_CPUS="${_ov_support}"
  elif [[ "${_ov_x1_support}" != "__UNSET__" ]]; then
    HC_SUPPORT_CPUS="${_ov_x1_support}"
  else
    HC_SUPPORT_CPUS="${def_support}"
  fi
  HC_X1_SUPPORT_CPUS="${_ov_x1_support}"
  [[ "${HC_X1_SUPPORT_CPUS}" == "__UNSET__" ]] && HC_X1_SUPPORT_CPUS="${HC_SUPPORT_CPUS}"

  if [[ "${_ov_media}" != "__UNSET__" ]]; then
    HC_MEDIA_CPUS="${_ov_media}"
  elif [[ "${_ov_x1_media}" != "__UNSET__" ]]; then
    HC_MEDIA_CPUS="${_ov_x1_media}"
  else
    HC_MEDIA_CPUS="${HC_MEDIA_CPUS:-8-11}"
  fi
  HC_X1_MEDIA_CPUS="${_ov_x1_media}"
  [[ "${HC_X1_MEDIA_CPUS}" == "__UNSET__" ]] && HC_X1_MEDIA_CPUS="${HC_MEDIA_CPUS}"

  [[ "${_ov_dataset}" != "__UNSET__" ]] && HC_DATASET_CPUS="${_ov_dataset}" || HC_DATASET_CPUS="${HC_DATASET_CPUS:-7}"
  [[ "${_ov_rec_cpus}" != "__UNSET__" ]] && HC_RECORDING_CPUS="${_ov_rec_cpus}" || HC_RECORDING_CPUS="${HC_RECORDING_CPUS:-${HC_MEDIA_CPUS}}"

  [[ "${_ov_v23_nice}" != "__UNSET__" ]] && HC_V23_NICE="${_ov_v23_nice}" || HC_V23_NICE="${HC_V23_NICE:--15}"
  [[ "${_ov_v23_rt}" != "__UNSET__" ]] && HC_V23_RTPRIO="${_ov_v23_rt}" || HC_V23_RTPRIO="${HC_V23_RTPRIO:-42}"
  [[ "${_ov_ctrl_nice}" != "__UNSET__" ]] && HC_CONTROL_NICE="${_ov_ctrl_nice}" || HC_CONTROL_NICE="${HC_CONTROL_NICE:--15}"
  [[ "${_ov_ctrl_rt}" != "__UNSET__" ]] && HC_CONTROL_RTPRIO="${_ov_ctrl_rt}" || HC_CONTROL_RTPRIO="${HC_CONTROL_RTPRIO:-40}"
  [[ "${_ov_marvin_nice}" != "__UNSET__" ]] && HC_MARVIN_NICE="${_ov_marvin_nice}" || HC_MARVIN_NICE="${HC_MARVIN_NICE:--15}"
  [[ "${_ov_marvin_rt}" != "__UNSET__" ]] && HC_MARVIN_RTPRIO="${_ov_marvin_rt}" || HC_MARVIN_RTPRIO="${HC_MARVIN_RTPRIO:-45}"
  if [[ "${_ov_cam_nice}" != "__UNSET__" ]]; then
    HC_CAMERA_NICE="${_ov_cam_nice}"
  elif [[ "${_ov_x1_cam_nice}" != "__UNSET__" ]]; then
    HC_CAMERA_NICE="${_ov_x1_cam_nice}"
  else
    HC_CAMERA_NICE="${HC_CAMERA_NICE:--3}"
  fi
  HC_X1_CAMERA_NICE="${_ov_x1_cam_nice}"
  [[ "${HC_X1_CAMERA_NICE}" == "__UNSET__" ]] && HC_X1_CAMERA_NICE="${HC_CAMERA_NICE}"
  [[ "${_ov_webrtc_nice}" != "__UNSET__" ]] && HC_WEBRTC_NICE="${_ov_webrtc_nice}" || HC_WEBRTC_NICE="${HC_WEBRTC_NICE:--2}"
  [[ "${_ov_rec_nice}" != "__UNSET__" ]] && HC_RECORDING_NICE="${_ov_rec_nice}" || HC_RECORDING_NICE="${HC_RECORDING_NICE:-5}"
  [[ "${_ov_min_cores}" != "__UNSET__" ]] && HC_TOPOLOGY_MIN_CORES="${_ov_min_cores}" || HC_TOPOLOGY_MIN_CORES="${HC_TOPOLOGY_MIN_CORES:-12}"
  [[ "${_ov_x1l_ecat}" != "__UNSET__" ]] && HC_X1L_ECAT_CPU="${_ov_x1l_ecat}"
  [[ "${_ov_vid_threads}" != "__UNSET__" ]] && HC_VIDEO_ENCODE_THREADS="${_ov_vid_threads}"
  [[ "${_ov_dep_threads}" != "__UNSET__" ]] && HC_DEPTH_ENCODE_THREADS="${_ov_dep_threads}"

  [[ "${_ov_fence_cpu}" != "__UNSET__" ]] && HC_FENCE_DAEMON_CPU="${_ov_fence_cpu}" || HC_FENCE_DAEMON_CPU="${HC_FENCE_DAEMON_CPU:-0}"
  [[ "${_ov_safe_sys}" != "__UNSET__" ]] && HC_SAFE_SYSTEM_CPUS="${_ov_safe_sys}" || HC_SAFE_SYSTEM_CPUS="${HC_SAFE_SYSTEM_CPUS:-0,8-11}"

  export HC_TOPOLOGY_MIN_CORES
  [[ -n "${HC_X1L_ECAT_CPU:-}" ]] && export HC_X1L_ECAT_CPU
  [[ -n "${HC_VIDEO_ENCODE_THREADS:-}" ]] && export HC_VIDEO_ENCODE_THREADS
  [[ -n "${HC_DEPTH_ENCODE_THREADS:-}" ]] && export HC_DEPTH_ENCODE_THREADS
  export HC_FENCE_DAEMON_CPU HC_SAFE_SYSTEM_CPUS
  export HC_V23_CPU HC_CONTROL_CPU HC_MARVIN_RT_CPU HC_RT_EXCLUSIVE_CPUS
  export HC_SUPPORT_CPUS HC_X1_SUPPORT_CPUS HC_MEDIA_CPUS HC_X1_MEDIA_CPUS
  export HC_DATASET_CPUS HC_RECORDING_CPUS
  export HC_V23_NICE HC_V23_RTPRIO HC_CONTROL_NICE HC_CONTROL_RTPRIO
  export HC_MARVIN_NICE HC_MARVIN_RTPRIO HC_CAMERA_NICE HC_X1_CAMERA_NICE HC_WEBRTC_NICE HC_RECORDING_NICE

  local min_cores="${HC_TOPOLOGY_MIN_CORES:-12}"
  if [[ ! "${min_cores}" =~ ^[0-9]+$ ]] || (( 10#${min_cores} < 1 )); then
    min_cores=12
  else
    min_cores="$(( 10#${min_cores} ))"
  fi
  export HC_TOPOLOGY_MIN_CORES="${min_cores}"

  local _auto_lines=""
  for _vname in "${_managed_vars[@]}"; do
    if [[ -z "${_is_user_override[${_vname}]:-}" && -n "${!_vname+x}" ]]; then
      _auto_lines+="${_vname}=${!_vname}"$'\n'
    fi
  done
  if [[ -n "${_auto_lines}" ]]; then
    export HC_TOPOLOGY_AUTO_EXPORTS="${_auto_lines%$'\n'}"
  else
    unset HC_TOPOLOGY_AUTO_EXPORTS
  fi

  if command -v taskset >/dev/null 2>&1 && [[ "$(nproc --all 2>/dev/null || echo 1)" -ge "${min_cores}" ]]; then
    export HC_TOPOLOGY_ACTIVE=1
  else
    export HC_TOPOLOGY_ACTIVE=0
  fi
}
