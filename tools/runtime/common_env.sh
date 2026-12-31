#!/usr/bin/env bash
# Shared runtime path, ROS 2, PYTHONPATH, and process-shutdown helpers for launchers.

hc_init_runtime_paths() {
  local root="$1"
  export HC_TELEOP_CONFIG_DIR="${HC_TELEOP_CONFIG_DIR:-${HOME}/HC-teleop-config}"
  HC_DEFAULT_MIDDLEWARE_CONFIG="${root}/middleware/config.yaml"
  if [[ -f "${HC_TELEOP_CONFIG_DIR}/middleware/config.yaml" ]]; then
    HC_DEFAULT_MIDDLEWARE_CONFIG="${HC_TELEOP_CONFIG_DIR}/middleware/config.yaml"
  fi
  export HC_TELEOP_DEPS_DIR="${HC_TELEOP_DEPS_DIR:-${root}/.deps}"
  if [[ -z "${HC_TELEOP_RUNTIME_DIR:-}" ]]; then
    if [[ -d "${root}/runtime" && -w "${root}/runtime" ]] || [[ ! -e "${root}/runtime" && -w "${root}" ]]; then
      export HC_TELEOP_RUNTIME_DIR="${root}/runtime"
    elif [[ "${EUID:-$(id -u)}" -eq 0 ]]; then
      export HC_TELEOP_RUNTIME_DIR="/var/lib/hc-teleop-robotic"
    else
      export HC_TELEOP_RUNTIME_DIR="${XDG_STATE_HOME:-${HOME}/.local/state}/hc-teleop-robotic"
    fi
  fi
  if [[ -z "${HC_LEROBOT_VENV:-}" ]]; then
    if [[ -x "${root}/.venv-lerobot/bin/python" ]]; then
      export HC_LEROBOT_VENV="${root}/.venv-lerobot"
    elif [[ -x "${HC_TELEOP_RUNTIME_DIR}/.venv-lerobot/bin/python" ]]; then
      export HC_LEROBOT_VENV="${HC_TELEOP_RUNTIME_DIR}/.venv-lerobot"
    elif [[ -w "${root}" ]]; then
      export HC_LEROBOT_VENV="${root}/.venv-lerobot"
    else
      export HC_LEROBOT_VENV="${HC_TELEOP_RUNTIME_DIR}/.venv-lerobot"
    fi
  fi
}

hc_setup_pythonpath() {
  local root="$1"
  hc_init_runtime_paths "${root}"
  export PYTHONUNBUFFERED=1
  export PYTHONPATH="${root}:${root}/upload_client:${HC_TELEOP_DEPS_DIR}${PYTHONPATH:+:${PYTHONPATH}}"
}

hc_cap_fastdds_rtprio() {
  # Custom ros2-fdds-ec builds spawn busy-wait FastDDS async/transport threads at
  # hardcoded SCHED_FIFO 80, which livelocks Python/ROS workers if RLIMIT_RTPRIO >= 80.
  # Cap soft RLIMIT_RTPRIO below 80 (default 60) while keeping all HC RT roles (40-45) enabled.
  local cap="${HC_RLIMIT_RTPRIO_CAP:-60}"
  case "${cap,,}" in
    off|none|false|0) return 0 ;;
  esac
  [[ "${cap}" =~ ^[0-9]+$ ]] || return 0
  local cur_soft=""
  cur_soft="$(ulimit -Sr 2>/dev/null || true)"
  if [[ "${cur_soft}" == "unlimited" ]] || ( [[ "${cur_soft}" =~ ^[0-9]+$ ]] && (( cur_soft > cap )) ); then
    ulimit -Sr "${cap}" 2>/dev/null || true
  fi
}

hc_configure_rmw() {
  hc_cap_fastdds_rtprio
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
    if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" && -n "${FASTDDS_DEFAULT_PROFILES_FILE:-}" ]]; then
      export FASTRTPS_DEFAULT_PROFILES_FILE="${FASTDDS_DEFAULT_PROFILES_FILE}"
    fi
    if [[ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]]; then
      local _env_dir _env_root _shm_cand
      _env_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" 2>/dev/null && pwd || true)"
      _env_root="$(cd -- "${_env_dir}/../.." 2>/dev/null && pwd || true)"
      for _shm_cand in \
        "${HC_TELEOP_CONFIG_DIR:-${HOME}/HC-teleop-config}/shm_profile.xml" \
        "/etc/hc-robot/shm_profile.xml" \
        "${HOME:+${HOME}/shm_profile.xml}" \
        "${_env_root:+${_env_root}/tools/runtime/shm_profile.default.xml}"; do
        if [[ -n "${_shm_cand}" && -f "${_shm_cand}" ]]; then
          export FASTRTPS_DEFAULT_PROFILES_FILE="${_shm_cand}"
          export FASTDDS_DEFAULT_PROFILES_FILE="${FASTDDS_DEFAULT_PROFILES_FILE:-${_shm_cand}}"
          break
        fi
      done
    fi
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
  local self_dir="" self_repo="" cand
  self_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" 2>/dev/null && pwd || true)"
  if [[ -n "${self_dir}" ]]; then
    self_repo="$(cd -- "${self_dir}/../.." 2>/dev/null && pwd || true)"
  fi
  for cand in \
    "${HC_CPU_TOPOLOGY_FILE:-}" \
    "${HC_TELEOP_CONFIG_DIR:-${HOME}/HC-teleop-config}/cpu_topology.env" \
    "/etc/hc-robot/cpu_topology.env" \
    "${HOME:+${HOME}/.config/hc-robot/cpu_topology.env}" \
    "${root:+$root/runtime/cpu_topology.local.env}" \
    "${root:+$root/tools/runtime/cpu_topology.env}" \
    "${root:+$root/../HC-teleop-robotic/runtime/cpu_topology.local.env}" \
    "${root:+$root/../HC-teleop-robotic/tools/runtime/cpu_topology.env}" \
    "${self_repo:+$self_repo/runtime/cpu_topology.local.env}" \
    "${self_repo:+$self_repo/tools/runtime/cpu_topology.env}" \
    "${self_repo:+$self_repo/../HC-teleop-robotic/runtime/cpu_topology.local.env}" \
    "${self_repo:+$self_repo/../HC-teleop-robotic/tools/runtime/cpu_topology.env}" \
    "/opt/hc-teleop-robotic/tools/runtime/cpu_topology.env" \
    "/home/niic/HC-teleop-robotic/runtime/cpu_topology.local.env" \
    "/home/niic/HC-teleop-robotic/tools/runtime/cpu_topology.env"; do
    if [[ -n "${cand}" && -f "${cand}" ]]; then
      printf '%s' "${cand}"
      return 0
    fi
  done
  return 1
}

hc_is_auto_exported_topology_var() {
  local name="${1:-}"
  local val="${2-${!name-}}"
  [[ -n "${HC_TOPOLOGY_AUTO_EXPORTS:-}" && -n "${name}" ]] || return 1
  local line target="${name}=${val}"
  while IFS= read -r line; do
    [[ "${line}" == "${target}" ]] && return 0
  done <<< "${HC_TOPOLOGY_AUTO_EXPORTS}"
  return 1
}

_hc_trim_ws() {
  local s="${1-}"
  s="${s#"${s%%[![:space:]]*}"}"
  s="${s%"${s##*[![:space:]]}"}"
  printf '%s' "${s}"
}

_hc_compact_cpu_spec() {
  local raw
  raw="$(_hc_trim_ws "${1-}")"
  _hc_parse_cpu_spec "${raw}" >/dev/null 2>&1 || return 1
  printf '%s' "${raw//[[:space:]]/}"
}

_hc_normalize_single_cpu_spec() {
  local raw="${1-}"
  local trimmed
  trimmed="$(_hc_trim_ws "${raw}")"
  local lower="${trimmed,,}"
  if [[ -z "${lower}" ]]; then
    printf '%s' ""
  elif [[ "${lower}" == "off" || "${lower}" == "none" || "${lower}" == "false" ]]; then
    printf '%s' "off"
  elif [[ "${lower}" == "auto" ]]; then
    printf '%s' "auto"
  elif _hc_compact_cpu_spec "${trimmed}"; then
    return 0
  else
    printf '%s' "${trimmed}"
  fi
}

_hc_normalize_pool_spec() {
  local raw="${1:-}"
  local fallback="${2:-}"
  local trimmed
  trimmed="$(_hc_trim_ws "${raw}")"
  local lower="${trimmed,,}"
  if [[ -z "${lower}" || "${lower}" == "auto" ]]; then
    printf '%s' "${fallback}"
  elif [[ "${lower}" == "off" || "${lower}" == "none" || "${lower}" == "false" ]]; then
    printf '%s' "off"
  elif _hc_compact_cpu_spec "${trimmed}"; then
    return 0
  else
    printf '%s' "${trimmed}"
  fi
}

hc_load_cpu_topology() {
  local root="${1:-}"
  local _managed_vars=(
    HC_SUPPORT_CPUS HC_X1_SUPPORT_CPUS HC_TELEOP_CPU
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
  local _ov_teleop_cpu="${HC_TELEOP_CPU-__UNSET__}"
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
  unset HC_X1L_MARVIN_RT_CPU HC_X1L_RT_EXCLUSIVE_CPUS HC_X1L_SUPPORT_CPUS \
        HC_STD_MARVIN_RT_CPU HC_STD_RT_EXCLUSIVE_CPUS HC_STD_SUPPORT_CPUS \
        HC_MARVIN_RT_CPU HC_RT_EXCLUSIVE_CPUS HC_SUPPORT_CPUS HC_X1_SUPPORT_CPUS
  if topo_file="$(hc_find_cpu_topology_file "${root}")"; then
    # A site topology is data, including when a privileged installer renders slices.
    local line name value
    local assignment='^[[:space:]]*(export[[:space:]]+)?(HC_[A-Z0-9_]+)[[:space:]]*=[[:space:]]*(.*)$'
    local scalar="^([\"']?)([a-zA-Z0-9_,.+:-]*)\\1[[:space:]]*(#.*)?$"
    while IFS= read -r line || [[ -n "$line" ]]; do
      line="${line%$'\r'}"
      [[ "$line" =~ ^[[:space:]]*(#.*)?$ ]] && continue
      if [[ ! "$line" =~ $assignment ]]; then
        echo "[HC] Invalid assignment in ${topo_file}" >&2
        return 2
      fi
      name="${BASH_REMATCH[2]}"
      value="${BASH_REMATCH[3]}"
      if [[ ! "$value" =~ $scalar ]]; then
        echo "[HC] Invalid value for ${name} in ${topo_file}" >&2
        return 2
      fi
      if [[ " ${_managed_vars[*]} " == *" ${name} "* ]]; then
        printf -v "$name" '%s' "${BASH_REMATCH[2]}"
      fi
    done < "${topo_file}"
    export HC_CPU_TOPOLOGY_RESOLVED="${topo_file}"
  fi
  local _file_x1l_marvin="${HC_X1L_MARVIN_RT_CPU-__UNSET__}"
  local _file_x1l_rt_excl="${HC_X1L_RT_EXCLUSIVE_CPUS-__UNSET__}"
  local _file_x1l_support="${HC_X1L_SUPPORT_CPUS-__UNSET__}"
  local _file_std_marvin="${HC_STD_MARVIN_RT_CPU-__UNSET__}"
  local _file_std_rt_excl="${HC_STD_RT_EXCLUSIVE_CPUS-__UNSET__}"
  local _file_std_support="${HC_STD_SUPPORT_CPUS-__UNSET__}"
  local _file_marvin_cpu="${HC_MARVIN_RT_CPU-__UNSET__}"
  local _file_rt_excl="${HC_RT_EXCLUSIVE_CPUS-__UNSET__}"
  local _file_support="${HC_SUPPORT_CPUS-__UNSET__}"
  local _file_x1_support="${HC_X1_SUPPORT_CPUS-__UNSET__}"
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
  elif pgrep -f "[j]oint_driver_redis|(^|/|[[:space:]])[t]est_redis([[:space:]]|$)" >/dev/null 2>&1; then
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

  local _ov_mode_marvin _ov_mode_rt_excl _ov_mode_support
  local _file_mode_marvin _file_mode_rt_excl _file_mode_support
  local def_marvin def_support def_rt_excl
  if [[ "${has_ecat}" -eq 1 ]]; then
    _ov_mode_marvin="${_ov_x1l_marvin}"
    _ov_mode_rt_excl="${_ov_x1l_rt_excl}"
    _ov_mode_support="${_ov_x1l_support}"
    _file_mode_marvin="${_file_x1l_marvin}"
    _file_mode_rt_excl="${_file_x1l_rt_excl}"
    _file_mode_support="${_file_x1l_support}"
    def_marvin="4"
    def_support="5-6"
    def_rt_excl="1-4"
  else
    _ov_mode_marvin="${_ov_std_marvin}"
    _ov_mode_rt_excl="${_ov_std_rt_excl}"
    _ov_mode_support="${_ov_std_support}"
    _file_mode_marvin="${_file_std_marvin}"
    _file_mode_rt_excl="${_file_std_rt_excl}"
    _file_mode_support="${_file_std_support}"
    def_marvin="1"
    def_support="4-6"
    def_rt_excl="1-3"
  fi

  _hc_pick_non_auto() {
    local cand="" trimmed="" lower=""
    for cand in "$@"; do
      [[ "${cand}" == "__UNSET__" ]] && continue
      trimmed="$(_hc_trim_ws "${cand}")"
      lower="${trimmed,,}"
      if [[ -n "${lower}" && "${lower}" != "auto" ]]; then
        printf '%s' "${trimmed}"
        return 0
      fi
    done
    return 1
  }

  if [[ "${_ov_v23_cpu}" != "__UNSET__" ]]; then
    HC_V23_CPU="${_ov_v23_cpu}"
  elif [[ -z "${HC_V23_CPU+x}" ]]; then
    HC_V23_CPU="2"
  fi
  HC_V23_CPU="$(_hc_normalize_single_cpu_spec "${HC_V23_CPU}")"

  if [[ "${_ov_ctrl_cpu}" != "__UNSET__" ]]; then
    HC_CONTROL_CPU="${_ov_ctrl_cpu}"
  elif [[ -z "${HC_CONTROL_CPU+x}" ]]; then
    HC_CONTROL_CPU="3"
  fi
  HC_CONTROL_CPU="$(_hc_normalize_single_cpu_spec "${HC_CONTROL_CPU}")"

  # Precedence aligned with tools/runtime/cpu_topology.py (prefer_mode_specific=True):
  # caller active-mode env > caller generic env > file active-mode > file generic > builtin default.
  HC_MARVIN_RT_CPU="$(_hc_pick_non_auto "${_ov_mode_marvin}" "${_ov_marvin_cpu}" "${_file_mode_marvin}" "${_file_marvin_cpu}" "${def_marvin}" || printf '%s' "${def_marvin}")"
  HC_RT_EXCLUSIVE_CPUS="$(_hc_pick_non_auto "${_ov_mode_rt_excl}" "${_ov_rt_excl}" "${_file_mode_rt_excl}" "${_file_rt_excl}" "${def_rt_excl}" || printf '%s' "${def_rt_excl}")"
  HC_RT_EXCLUSIVE_CPUS="$(_hc_normalize_pool_spec "${HC_RT_EXCLUSIVE_CPUS}" "${def_rt_excl}")"

  HC_SUPPORT_CPUS="$(_hc_pick_non_auto "${_ov_mode_support}" "${_ov_support}" "${_ov_x1_support}" "${_file_mode_support}" "${_file_support}" "${_file_x1_support}" "${def_support}" || printf '%s' "${def_support}")"
  HC_SUPPORT_CPUS="$(_hc_normalize_pool_spec "${HC_SUPPORT_CPUS}" "${def_support}")"
  if [[ "${_ov_x1_support}" != "__UNSET__" ]]; then
    HC_X1_SUPPORT_CPUS="$(_hc_normalize_pool_spec "${_ov_x1_support}" "${HC_SUPPORT_CPUS}")"
  else
    HC_X1_SUPPORT_CPUS="${HC_SUPPORT_CPUS}"
  fi
  # Keep adapters/start.sh unmodified: when HC_SUPPORT_CPUS is "off", its _resolve_teleop_cpu()
  # falls back to printing HC_SUPPORT_CPUS ("off") for HC_TELEOP_CPU=auto or 1..4 unless
  # HC_TELEOP_CPU itself is normalized to "off".
  if [[ "${HC_SUPPORT_CPUS}" == "off" ]]; then
    local _teleop_norm=""
    [[ "${_ov_teleop_cpu}" != "__UNSET__" ]] && _teleop_norm="$(_hc_trim_ws "${_ov_teleop_cpu}")"
    _teleop_norm="${_teleop_norm,,}"
    if [[ "${_ov_teleop_cpu}" == "__UNSET__" || "${_teleop_norm}" == "auto" || "${_teleop_norm}" =~ ^[1-4]$ ]]; then
      HC_TELEOP_CPU="off"
      export HC_TELEOP_CPU
    else
      HC_TELEOP_CPU="${_ov_teleop_cpu}"
      export HC_TELEOP_CPU
    fi
  elif [[ "${_ov_teleop_cpu}" != "__UNSET__" ]]; then
    HC_TELEOP_CPU="${_ov_teleop_cpu}"
    export HC_TELEOP_CPU
  fi

  if [[ "${_ov_media}" != "__UNSET__" ]]; then
    HC_MEDIA_CPUS="${_ov_media}"
  elif [[ "${_ov_x1_media}" != "__UNSET__" ]]; then
    HC_MEDIA_CPUS="${_ov_x1_media}"
  else
    HC_MEDIA_CPUS="${HC_MEDIA_CPUS:-8-11}"
  fi
  HC_MEDIA_CPUS="$(_hc_normalize_pool_spec "${HC_MEDIA_CPUS}" "8-11")"
  HC_X1_MEDIA_CPUS="${_ov_x1_media}"
  if [[ "${HC_X1_MEDIA_CPUS}" == "__UNSET__" ]]; then
    HC_X1_MEDIA_CPUS="${HC_MEDIA_CPUS}"
  else
    HC_X1_MEDIA_CPUS="$(_hc_normalize_pool_spec "${HC_X1_MEDIA_CPUS}" "${HC_MEDIA_CPUS}")"
  fi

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
  [[ "${_ov_rec_nice}" != "__UNSET__" ]] && HC_RECORDING_NICE="${_ov_rec_nice}" || HC_RECORDING_NICE="${HC_RECORDING_NICE:-0}"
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

  if command -v taskset >/dev/null 2>&1 && _hc_topology_cpus_satisfy_min_cores "${min_cores}" "${HC_MEDIA_CPUS:-}" "${HC_SUPPORT_CPUS:-}"; then
    export HC_TOPOLOGY_ACTIVE=1
  else
    export HC_TOPOLOGY_ACTIVE=0
  fi
}

_hc_parse_cpu_spec() {
  local spec
  spec="$(_hc_trim_ws "${1-}")"
  [[ -z "${spec}" || "${spec}" == *, || "${spec}" == ,* || "${spec}" == *,,* ]] && return 1
  local -a parts=()
  local IFS=',' part start end idx emitted=0
  read -r -a parts <<< "${spec}"
  for part in "${parts[@]}"; do
    part="$(_hc_trim_ws "${part}")"
    [[ -z "${part}" ]] && return 1
    if [[ "${part}" =~ ^([0-9]+)-([0-9]+)$ ]]; then
      start="$(( 10#${BASH_REMATCH[1]} ))"
      end="$(( 10#${BASH_REMATCH[2]} ))"
      (( end < start )) && return 1
      for (( idx = start; idx <= end; idx++ )); do
        printf '%s\n' "${idx}"
        emitted=$(( emitted + 1 ))
      done
    elif [[ "${part}" =~ ^([0-9]+)$ ]]; then
      printf '%s\n' "$(( 10#${BASH_REMATCH[1]} ))"
      emitted=$(( emitted + 1 ))
    else
      return 1
    fi
  done
  (( emitted > 0 ))
}

_hc_read_cgroup_cpuset_spec() {
  local proc_cg="${_HC_PROC_CGROUP_FILE:-/proc/self/cgroup}"
  local cg_root="${_HC_CGROUP_ROOT_DIR:-/sys/fs/cgroup}"
  cg_root="${cg_root%/}"
  local v2_rel="" v1_rel="" has_v2=0 has_v1_cpuset=0 _hid _ctls _rel
  if [[ -r "${proc_cg}" ]]; then
    while IFS=':' read -r _hid _ctls _rel || [[ -n "${_hid}${_ctls}${_rel}" ]]; do
      if [[ -z "${_ctls}" && "${has_v2}" -eq 0 ]]; then
        has_v2=1
        v2_rel="${_rel#/}"
      elif [[ ",${_ctls}," == *",cpuset,"* && "${has_v1_cpuset}" -eq 0 ]]; then
        has_v1_cpuset=1
        v1_rel="${_rel#/}"
      fi
    done < "${proc_cg}"
  fi

  local -a bases=()
  if (( has_v2 )); then
    if [[ -n "${v2_rel}" ]]; then
      bases+=("${cg_root}/${v2_rel}")
    else
      bases+=("${cg_root}")
    fi
  fi
  if (( has_v1_cpuset )); then
    if [[ -n "${v1_rel}" ]]; then
      bases+=("${cg_root}/cpuset/${v1_rel}" "${cg_root}/${v1_rel}")
    else
      bases+=("${cg_root}/cpuset")
    fi
  fi
  bases+=("${cg_root}" "${cg_root}/cpuset")

  local cur stop_dir fname raw
  for cur in "${bases[@]}"; do
    cur="${cur%/}"
    stop_dir="${cg_root}"
    [[ "${cur}" == "${cg_root}/cpuset/"* ]] && stop_dir="${cg_root}/cpuset"
    while [[ -n "${cur}" ]]; do
      for fname in cpuset.cpus.effective cpuset.effective_cpus cpuset.cpus; do
        if [[ -r "${cur}/${fname}" ]]; then
          raw="$(<"${cur}/${fname}")"
          raw="${raw//[[:space:]]/}"
          if [[ -n "${raw}" ]]; then
            printf '%s\n' "${raw}"
            return 0
          fi
        fi
      done
      [[ "${cur}" == "${stop_dir}" || "${cur}" == "${cg_root}" || "${cur}" == "/" ]] && break
      cur="${cur%/*}"
    done
  done
  return 0
}

_hc_cgroup_primary_path() {
  local proc_cg="${1:-/proc/self/cgroup}"
  [[ -r "${proc_cg}" ]] || return 1
  local v2_path="" systemd_path="" fallback_path="" _hid _ctls _rel
  while IFS=':' read -r _hid _ctls _rel || [[ -n "${_hid}${_ctls}${_rel}" ]]; do
    [[ -n "${_rel}" ]] || continue
    if [[ "${_hid}" == "0" && -z "${_ctls}" ]]; then
      v2_path="${_rel}"
    elif [[ "${_ctls}" == "name=systemd" && -z "${systemd_path}" ]]; then
      systemd_path="${_rel}"
    elif [[ -z "${fallback_path}" ]]; then
      fallback_path="${_rel}"
    fi
  done < "${proc_cg}"
  local chosen="${v2_path:-${systemd_path:-${fallback_path}}}"
  [[ -n "${chosen}" ]] || return 1
  printf '%s\n' "${chosen}"
}

_hc_topology_cpus_satisfy_min_cores() {
  local min_cores="$1"
  local media_spec="${2:-}"
  local support_spec="${3:-}"
  local online_file="${_HC_CPU_ONLINE_FILE:-/sys/devices/system/cpu/online}"
  local -A online_set=() cgroup_set=() effective_set=()
  local has_online=0 has_cgroup=0 cpu raw_online raw_cg parsed

  if [[ -r "${online_file}" ]]; then
    raw_online="$(<"${online_file}")"
    if parsed="$(_hc_parse_cpu_spec "${raw_online}" 2>/dev/null)" && [[ -n "${parsed}" ]]; then
      has_online=1
      while IFS= read -r cpu; do
        [[ -n "${cpu}" ]] && online_set["${cpu}"]=1
      done <<< "${parsed}"
    fi
  fi

  local proc_cg="${_HC_PROC_CGROUP_FILE:-/proc/self/cgroup}"
  local cg_root="${_HC_CGROUP_ROOT_DIR:-/sys/fs/cgroup}"
  cg_root="${cg_root%/}"
  local ctrl_dir="${_HC_SYSTEMD_CONTROL_DIR:-/run/systemd/system.control}"
  local cg_primary=""
  cg_primary="$(_hc_cgroup_primary_path "${proc_cg}" 2>/dev/null || true)"
  local in_hc_or_fenced_slice=0
  if [[ -n "${cg_primary}" && "${cg_primary}" =~ (^|/)(hc-rt|hc-support|hc-media|hc-background)\.slice(/|$) ]]; then
    in_hc_or_fenced_slice=1
  fi

  raw_cg="$(_hc_read_cgroup_cpuset_spec 2>/dev/null || true)"
  if [[ -n "${raw_cg}" && "${in_hc_or_fenced_slice}" -eq 0 ]]; then
    if parsed="$(_hc_parse_cpu_spec "${raw_cg}" 2>/dev/null)" && [[ -n "${parsed}" ]]; then
      has_cgroup=1
      while IFS= read -r cpu; do
        [[ -n "${cpu}" ]] && cgroup_set["${cpu}"]=1
      done <<< "${parsed}"
    fi
    # When install_slices.sh --fence-system fenced user.slice/system.slice,
    # do not treat that intentional OS fence as a small container even if
    # HC_SAFE_SYSTEM_CPUS drifted after running auto_tune_hardware.py.
    if (( has_cgroup && has_online )) && [[ -n "${cg_primary}" && "${cg_primary}" =~ (^|/)(user|system)\.slice(/|$) ]]; then
      if [[ -n "${HC_SAFE_SYSTEM_CPUS:-}" ]]; then
        local -A _safe_set=()
        local _safe_parsed _s_cpu _same=1
        if _safe_parsed="$(_hc_parse_cpu_spec "${HC_SAFE_SYSTEM_CPUS}" 2>/dev/null)" && [[ -n "${_safe_parsed}" ]]; then
          while IFS= read -r _s_cpu; do
            [[ -n "${_s_cpu}" && -n "${online_set[${_s_cpu}]:-}" ]] && _safe_set["${_s_cpu}"]=1
          done <<< "${_safe_parsed}"
          if (( ${#_safe_set[@]} > 0 && ${#_safe_set[@]} == ${#cgroup_set[@]} )); then
            for _s_cpu in "${!_safe_set[@]}"; do
              if [[ -z "${cgroup_set[${_s_cpu}]:-}" ]]; then
                _same=0; break
              fi
            done
            if (( _same == 1 )); then
              in_hc_or_fenced_slice=1
              has_cgroup=0
            fi
          fi
        fi
      fi
      if (( in_hc_or_fenced_slice == 0 )) && [[ -d "${cg_root}/hc-rt.slice" ]]; then
        if [[ -f "${ctrl_dir}/user.slice.d/50-AllowedCPUs.conf" || -f "${ctrl_dir}/system.slice.d/50-AllowedCPUs.conf" ]]; then
          in_hc_or_fenced_slice=1
          has_cgroup=0
        elif [[ -r "${cg_root}/cpuset.cpus.effective" ]]; then
          local _root_eff_raw _root_eff_parsed _r_cpu _root_all=1
          local -A _root_set=()
          _root_eff_raw="$(<"${cg_root}/cpuset.cpus.effective")"
          if _root_eff_parsed="$(_hc_parse_cpu_spec "${_root_eff_raw}" 2>/dev/null)" && [[ -n "${_root_eff_parsed}" ]]; then
            while IFS= read -r _r_cpu; do
              [[ -n "${_r_cpu}" ]] && _root_set["${_r_cpu}"]=1
            done <<< "${_root_eff_parsed}"
            for _r_cpu in "${!online_set[@]}"; do
              if [[ -z "${_root_set[${_r_cpu}]:-}" ]]; then
                _root_all=0; break
              fi
            done
            if (( _root_all == 1 )); then
              local _pinned_slice _pinned_raw=""
              for _pinned_slice in user.slice system.slice; do
                if [[ -r "${cg_root}/${_pinned_slice}/cpuset.cpus" ]]; then
                  _pinned_raw="$(<"${cg_root}/${_pinned_slice}/cpuset.cpus")"
                  _pinned_raw="${_pinned_raw//[[:space:]]/}"
                  if [[ -n "${_pinned_raw}" ]]; then
                    in_hc_or_fenced_slice=1
                    has_cgroup=0
                    break
                  fi
                fi
              done
            fi
          fi
        fi
      fi
    fi
  fi

  if (( has_online && has_cgroup )); then
    for cpu in "${!online_set[@]}"; do
      [[ -n "${cgroup_set[${cpu}]:-}" ]] && effective_set["${cpu}"]=1
    done
  elif (( has_online )); then
    for cpu in "${!online_set[@]}"; do
      effective_set["${cpu}"]=1
    done
  elif (( has_cgroup )); then
    for cpu in "${!cgroup_set[@]}"; do
      effective_set["${cpu}"]=1
    done
  else
    local fallback_cnt
    fallback_cnt="$(nproc 2>/dev/null || echo 1)"
    [[ "${fallback_cnt}" =~ ^[0-9]+$ ]] || fallback_cnt=1
    (( 10#${fallback_cnt} >= min_cores ))
    return $?
  fi

  (( ${#effective_set[@]} >= min_cores )) || return 1

  local pool_spec pool_hit
  for pool_spec in "${media_spec}" "${support_spec}"; do
    [[ -z "${pool_spec}" || "${pool_spec}" == "off" ]] && continue
    parsed="$(_hc_parse_cpu_spec "${pool_spec}" 2>/dev/null)" || return 1
    [[ -n "${parsed}" ]] || return 1
    pool_hit=0
    while IFS= read -r cpu; do
      if [[ -n "${cpu}" && -n "${effective_set[${cpu}]:-}" ]]; then
        pool_hit=1
        break
      fi
    done <<< "${parsed}"
    (( pool_hit == 1 )) || return 1
  done
  return 0
}

hc_stdout_is_journal_stream() {
  # Per systemd.exec(5), JOURNAL_STREAM is inherited across child processes even
  # when stdout is redirected to a log file; verify fd 1's actual st_dev:st_ino.
  [[ -n "${JOURNAL_STREAM:-}" ]] || return 1
  local _fd _fd1_id=""
  exec {_fd}>&1
  _fd1_id="$(stat -Lc '%d:%i' "/proc/self/fd/${_fd}" 2>/dev/null || true)"
  exec {_fd}>&-
  [[ -n "${_fd1_id}" && "${_fd1_id}" == "${JOURNAL_STREAM}" ]]
}

hc_enter_systemd_slice() {
  # Move `pid` (default: current shell `$$`) into one of the 4 allowlisted HC
  # systemd cgroup v2 slices via `/usr/local/libexec/hc-move-to-slice`.
  local slice="$1"
  local pid="${2:-$$}"
  local tag="${3:-proc}"
  case "${slice}" in
    hc-rt.slice|hc-support.slice|hc-media.slice|hc-background.slice) ;;
    *) return 2 ;;
  esac
  [[ "${HC_SYSTEMD_SLICE_ENTER:-1}" != "0" ]] || return 1
  local cgroup_file="${_HC_PROC_CGROUP_FILE:-/proc/${pid}/cgroup}"
  local slice_re="(^|/)${slice//./\\.}(/|$)"
  local _cur_cg=""
  _cur_cg="$(_hc_cgroup_primary_path "${cgroup_file}" 2>/dev/null || true)"
  if [[ -n "${_cur_cg}" && "${_cur_cg}" =~ ${slice_re} ]]; then
    return 0
  fi

  local helper=""
  if [[ "${EUID}" -eq 0 ]]; then
    if [[ -x /usr/local/libexec/hc-move-to-slice ]]; then
      helper="/usr/local/libexec/hc-move-to-slice"
    elif [[ -n "${PROJECT_ROOT:-}" && -x "${PROJECT_ROOT}/tools/runtime/systemd/hc-move-to-slice" ]]; then
      helper="${PROJECT_ROOT}/tools/runtime/systemd/hc-move-to-slice"
    fi
    [[ -n "${helper}" ]] || return 1
    env -u SUDO_UID "${helper}" "${slice}" "${pid}" "${tag}" </dev/null >/dev/null 2>&1 || return 1
  else
    helper="${HC_SYSTEMD_SLICE_HELPER:-/usr/local/libexec/hc-move-to-slice}"
    [[ -x "${helper}" ]] || return 1
    command -v sudo >/dev/null 2>&1 || return 1
    sudo -n "${helper}" "${slice}" "${pid}" "${tag}" </dev/null >/dev/null 2>&1 || return 1
  fi
  _cur_cg="$(_hc_cgroup_primary_path "${cgroup_file}" 2>/dev/null || true)"
  [[ -n "${_cur_cg}" && "${_cur_cg}" =~ ${slice_re} ]]
}

hc_configure_rt_slice_v23_cpus() {
  # Slice-bounded intra-RT thread placement for humanoid_motion_control_node.
  # When hc-rt.slice spans kernel isolcpus (e.g. AllowedCPUs=1-6 with isolcpus=1,2,3),
  # leaving threads unpinned parks all FastDDS auxiliary threads onto CPU 1 (ecat_task),
  # while packing them onto single-core CPU 4 contends with hc_tj_marvin_bridge (FF 45)
  # and OS/softirqs. Pin v23 main RT thread to HC_V23_CPU (CPU 2) and prefer topology
  # support CPUs (CPU 5-6) inside hc-rt.slice for FastDDS auxiliary threads.
  local slice_isolated="${1:-0}"
  local status_file="${_HC_PROC_STATUS_FILE:-/proc/self/status}"
  local isolated_file="${_HC_CPU_ISOLATED_FILE:-/sys/devices/system/cpu/isolated}"
  local inherited_spec=""
  inherited_spec="$(awk '/^Cpus_allowed_list:/{print $2; exit}' "${status_file}" 2>/dev/null || true)"

  if [[ "${slice_isolated}" != "1" || -z "${inherited_spec}" ]]; then
    export HC_V23_CPU="off"
    export HC_SUPPORT_CPUS="${inherited_spec:-off}"
    return 0
  fi

  local parsed_allowed=""
  parsed_allowed="$(_hc_parse_cpu_spec "${inherited_spec}" 2>/dev/null || true)"
  if [[ -z "${parsed_allowed}" ]]; then
    export HC_V23_CPU="off"
    export HC_SUPPORT_CPUS="${inherited_spec:-off}"
    return 0
  fi

  local -A allowed_set=()
  local -a allowed_list=()
  local cpu=""
  while IFS= read -r cpu; do
    [[ -n "${cpu}" ]] || continue
    allowed_set["${cpu}"]=1
    allowed_list+=("${cpu}")
  done <<< "${parsed_allowed}"

  local -A isolated_set=()
  local iso_spec=""
  if [[ -r "${isolated_file}" ]]; then
    iso_spec="$(tr -d '[:space:]' < "${isolated_file}" 2>/dev/null || true)"
  fi
  if [[ -n "${iso_spec}" ]]; then
    local parsed_iso=""
    parsed_iso="$(_hc_parse_cpu_spec "${iso_spec}" 2>/dev/null || true)"
    while IFS= read -r cpu; do
      [[ -n "${cpu}" ]] && isolated_set["${cpu}"]=1
    done <<< "${parsed_iso}"
  fi

  local -A pref_support_set=()
  local pref_sup_spec="${HC_SUPPORT_CPUS:-}"
  case "${pref_sup_spec,,}" in
    ""|off|none|false|auto) ;;
    *)
      local parsed_pref=""
      parsed_pref="$(_hc_parse_cpu_spec "${pref_sup_spec}" 2>/dev/null || true)"
      while IFS= read -r cpu; do
        [[ -n "${cpu}" ]] && pref_support_set["${cpu}"]=1
      done <<< "${parsed_pref}"
      ;;
  esac

  local requested_v23="${HC_V23_CPU:-2}"
  local target_v23="off"
  case "${requested_v23,,}" in
    off|none|false)
      target_v23="off"
      ;;
    auto|"")
      if [[ -n "${allowed_set[2]:-}" ]]; then
        target_v23="2"
      fi
      ;;
    *)
      if [[ "${requested_v23}" =~ ^[0-9]+$ && -n "${allowed_set[${requested_v23}]:-}" ]]; then
        target_v23="${requested_v23}"
      elif [[ -n "${allowed_set[2]:-}" ]]; then
        target_v23="2"
      fi
      ;;
  esac

  # Aux CPU selection strictly inside hc-rt.slice (never CPU 0, never target_v23):
  #   1. Preferred HC_SUPPORT_CPUS (e.g. 5,6) that are non-isolated inside hc-rt.slice
  #   2. Non-isolated CPUs avoiding marvin_rt_cpu (e.g. CPU 4 on X1/X1L)
  #   3. Any non-isolated CPUs inside hc-rt.slice (e.g. CPU 4 on legacy 1-4 slice)
  #   4. Fallback excluding ecat_cpu (CPU 1) when all slice CPUs are isolated
  local marvin_cpu="${HC_MARVIN_RT_CPU:-${HC_X1L_MARVIN_RT_CPU:-4}}"
  local ecat_cpu="${HC_X1L_ECAT_CPU:-1}"
  local -a sup_aux=() non_iso_no_marvin=() non_iso_aux=() fallback_no_ecat=() fallback_any=()
  for cpu in "${allowed_list[@]}"; do
    [[ "${cpu}" == "${target_v23}" || "${cpu}" == "0" ]] && continue
    fallback_any+=("${cpu}")
    [[ "${cpu}" != "${ecat_cpu}" ]] && fallback_no_ecat+=("${cpu}")
    if [[ -z "${isolated_set[${cpu}]:-}" ]]; then
      non_iso_aux+=("${cpu}")
      [[ "${cpu}" != "${marvin_cpu}" ]] && non_iso_no_marvin+=("${cpu}")
      [[ -n "${pref_support_set[${cpu}]:-}" ]] && sup_aux+=("${cpu}")
    fi
  done

  local aux_spec=""
  if (( ${#sup_aux[@]} > 0 )); then
    aux_spec="$(IFS=,; echo "${sup_aux[*]}")"
  elif (( ${#non_iso_no_marvin[@]} > 0 )); then
    aux_spec="$(IFS=,; echo "${non_iso_no_marvin[*]}")"
  elif (( ${#non_iso_aux[@]} > 0 )); then
    aux_spec="$(IFS=,; echo "${non_iso_aux[*]}")"
  elif (( ${#fallback_no_ecat[@]} > 0 )); then
    aux_spec="$(IFS=,; echo "${fallback_no_ecat[*]}")"
  elif (( ${#fallback_any[@]} > 0 )); then
    aux_spec="$(IFS=,; echo "${fallback_any[*]}")"
  else
    aux_spec="${inherited_spec}"
  fi

  export HC_V23_CPU="${target_v23}"
  export HC_SUPPORT_CPUS="${aux_spec}"
}
