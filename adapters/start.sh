#!/usr/bin/env bash
# Generic robot-profile controller: IK solver and VR-to-standard-command adapter.
set -euo pipefail

COMPONENT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${COMPONENT_DIR}/.." && pwd)"
source "${PROJECT_ROOT}/tools/runtime/common_env.sh"
hc_init_runtime_paths "${PROJECT_ROOT}"
source "${PROJECT_ROOT}/tools/runtime/motion_paths.sh"
MIDDLEWARE_CONFIG="${HC_MIDDLEWARE_CONFIG:-${PROJECT_ROOT}/middleware/config.yaml}"
LOG_DIR=""
PIDS=()
_CLEANED=0

log() { echo -e "\033[1;34m[HC-Control]\033[0m $*"; }
warn() { echo -e "\033[1;33m[HC-Control WARN]\033[0m $*"; }
err() { echo -e "\033[1;31m[HC-Control ERR]\033[0m $*" >&2; }

cleanup() {
  if [[ "${_CLEANED}" -eq 1 ]]; then return; fi
  _CLEANED=1
  warn "正在关闭通用逆解与遥操作控制节点..."
  hc_stop_pids "${PIDS[@]}"
  log "通用控制层已退出；外部硬件适配项目未被触碰。"
}
trap cleanup EXIT
trap 'exit 0' HUP INT TERM

while [[ $# -gt 0 ]]; do
  case "$1" in
    --log-dir)
      [[ $# -ge 2 ]] || { err "--log-dir 需要目录参数"; exit 2; }
      LOG_DIR="$2"; shift 2 ;;
    --config)
      [[ $# -ge 2 ]] || { err "--config 需要 YAML 路径"; exit 2; }
      MIDDLEWARE_CONFIG="$2"; shift 2 ;;
    -h|--help)
      echo "用法: $0 [--config middleware/config.yaml] [--log-dir DIR]"
      echo "只启动通用 IK 与遥操作控制；X1 等硬件驱动须由独立适配项目启动。"
      _CLEANED=1; exit 0 ;;
    *) err "未知参数: $1"; exit 2 ;;
  esac
done

if [[ -z "${LOG_DIR}" ]]; then
  LOG_DIR="${HC_TELEOP_RUNTIME_DIR}/control_logs/session_$(date +'%Y%m%d_%H%M%S')"
fi
mkdir -p "${LOG_DIR}"

hc_configure_rmw
hc_source_ros_humble "${PROJECT_ROOT}" 0
hc_source_motion_setup "${HC_MOTION_INSTALL}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$(PYTHONPATH="${PROJECT_ROOT}" /usr/bin/python3 -m adapters.core.runtime_config domain "${MIDDLEWARE_CONFIG}")}"
hc_setup_pythonpath "${PROJECT_ROOT}"
export HC_MIDDLEWARE_CONFIG="${MIDDLEWARE_CONFIG}"

hc_resolve_profile_vars "${MIDDLEWARE_CONFIG}"
export HC_ROBOT_CONFIG_ROOT="${ROBOT_CONFIG_ROOT}"
export HC_ROBOT_NAME="${ROBOT_NAME}"
PROFILE_DIR="${ROBOT_CONFIG_ROOT}/${ROBOT_NAME}"
CONTROLLER_YML="${HC_CONTROLLER_CONFIG:-${PROFILE_DIR}/controller_v23.yml}"
ARM_CONFIG="${HC_ARM_TELEOP_CONFIG:-${PROFILE_DIR}/arm_teleop.yaml}"
CONTROL_BACKEND="$(/usr/bin/python3 -m adapters.core.runtime_config backend "${ARM_CONFIG}")"
if [[ -f "${PROFILE_DIR}/robot_api.yaml" && "${CONTROL_BACKEND}" == motion ]]; then
  [[ "$(realpath -- "${ARM_CONFIG}")" == "${PROFILE_DIR}/arm_teleop.yaml" ]] || {
    err "统一 profile 必须使用同一 arm_teleop.yaml 和 Motion 后端"; exit 2;
  }
fi
export HC_ARM_TELEOP_CONFIG="${ARM_CONFIG}"
MOTION_INSTALL="${HC_MOTION_INSTALL:-${PROJECT_ROOT}/install_motion}"
MOTION_CPP_BIN="${HC_MOTION_CPP_BIN:-${MOTION_INSTALL}/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node}"
V23_CPP_BIN="${PROJECT_ROOT}/adapters/v23/cpp/build/controller_v2_3_ros2_cpp"
V23_SCRIPT="${PROJECT_ROOT}/adapters/v23/script/control_v2_3_ros2.py"
CONTROLLER_PREFIX="${HC_CONTROLLER_PREFIX:-${HOME}/miniconda3/envs/hc-teleop-controller}"
CONTROLLER_COMMAND=()

REQUIRED=("${ARM_CONFIG}")
[[ "${CONTROL_BACKEND}" == motion ]] || REQUIRED+=("${V23_SCRIPT}" "${CONTROLLER_YML}")
for required in "${REQUIRED[@]}"; do
  if [[ ! -f "${required}" ]]; then err "缺少机器人配置或程序: ${required}"; exit 2; fi
done
if ! /usr/bin/python3 -c 'import numpy, rclpy, yaml' 2>/dev/null; then
  err "系统 Python 缺少遥操作运行依赖（numpy/rclpy/yaml）"
  err "请运行 ${PROJECT_ROOT}/install.sh"
  exit 2
fi

if [[ "${CONTROL_BACKEND}" == motion ]]; then
  [[ -f "${MOTION_INSTALL}/setup.bash" ]] || { err "请先运行 ./bootstrap_colcon.sh build"; exit 2; }
  for file in motion.yaml sdk.yaml channels.yaml tools.yaml; do
    [[ -f "${PROFILE_DIR}/motion/${file}" ]] || { err "当前机器人缺少 motion/${file}"; exit 2; }
  done
  CONTROLLER_COMMAND=("${PROJECT_ROOT}/tools/run_motion.sh" --profile "${PROFILE_DIR}")
elif [[ "${CONTROL_BACKEND}" != v23 ]]; then
  err "HC_CONTROL_BACKEND 必须是 motion 或 v23"; exit 2
elif [[ "${HC_V23_CPP:-1}" != "0" && ( -x "${MOTION_CPP_BIN}" || -x "${V23_CPP_BIN}" ) ]]; then
  if [[ -x "${MOTION_CPP_BIN}" ]]; then
    export HC_CPP_FULL_BODY_OUTPUT="${HC_CPP_FULL_BODY_OUTPUT:-1}"
  fi
  "${PROJECT_ROOT}/run_generic_controller.sh" --check
  CONTROLLER_COMMAND=("${PROJECT_ROOT}/run_generic_controller.sh" v23)
elif [[ -x "${CONTROLLER_PREFIX}/bin/python" ]]; then
  export HC_CONTROLLER_PREFIX="${CONTROLLER_PREFIX}"
  "${PROJECT_ROOT}/run_generic_controller.sh" --check
  CONTROLLER_COMMAND=("${PROJECT_ROOT}/run_generic_controller.sh" v23)
else
  if ! /usr/bin/python3 -c 'import numpy, pinocchio, rclpy, yaml' 2>/dev/null; then
    err "系统 Python 缺少 Pinocchio 控制依赖，且未找到 ${CONTROLLER_PREFIX}"
    err "请运行 ${PROJECT_ROOT}/install.sh 或设置 HC_CONTROLLER_PREFIX"
    exit 2
  fi
  warn "未找到独立控制器环境，使用系统 ROS 2 Python/Pinocchio"
  CONTROLLER_COMMAND=(/usr/bin/python3 -u "${V23_SCRIPT}" "${CONTROLLER_YML}")
fi

log "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
log "机器人配置: ${ROBOT_NAME} (${PROFILE_DIR})"
log "启动 ${CONTROL_BACKEND} 逆解..."
_wait_for_solver_startup() {
  local solver_pid="$1"
  local solver_log="$2"
  local wait_ms="${HC_SOLVER_STARTUP_WAIT_MS:-2000}"
  local min_ms="${HC_SOLVER_STARTUP_MIN_MS:-200}"
  local step_ms=50
  local elapsed_ms=0
  while (( elapsed_ms < wait_ms )); do
    if ! kill -0 "${solver_pid}" 2>/dev/null; then
      err "${CONTROL_BACKEND} 逆解进程启动失败（已提前退出），请检查 ${solver_log}"
      return 1
    fi
    if (( elapsed_ms >= min_ms )) && [[ -s "${solver_log}" ]]; then
      return 0
    fi
    sleep 0.05
    elapsed_ms=$(( elapsed_ms + step_ms ))
  done
  kill -0 "${solver_pid}" 2>/dev/null
}

SUPPORT_TASKSET=()
if command -v taskset >/dev/null 2>&1 && [[ "$(nproc --all 2>/dev/null || echo 1)" -ge 12 ]]; then
  if pgrep -f "[j]oint_driver_redis" >/dev/null 2>&1; then
    DEFAULT_SUPPORT_CPUS="5"
  else
    DEFAULT_SUPPORT_CPUS="4-5"
  fi
  export HC_SUPPORT_CPUS="${HC_SUPPORT_CPUS:-${DEFAULT_SUPPORT_CPUS}}"
  export HC_V23_CPU="${HC_V23_CPU:-2}"
  export HC_V23_RTPRIO="${HC_V23_RTPRIO:-42}"
  export HC_V23_NICE="${HC_V23_NICE:--15}"
  export RMW_FASTRTPS_PUBLICATION_MODE="${RMW_FASTRTPS_PUBLICATION_MODE:-ASYNCHRONOUS}"
  [[ "${HC_SUPPORT_CPUS}" != "off" ]] && SUPPORT_TASKSET=(taskset -c "${HC_SUPPORT_CPUS}")
fi

SOLVER_NICE_PREFIX=()
if nice -n "${HC_V23_NICE:--15}" true >/dev/null 2>&1; then
  SOLVER_NICE_PREFIX=(nice -n "${HC_V23_NICE:--15}")
fi
SOLVER_LOG="${LOG_DIR}/${CONTROL_BACKEND}_solver.log"
setsid "${SUPPORT_TASKSET[@]}" "${SOLVER_NICE_PREFIX[@]}" /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" -- "${CONTROLLER_COMMAND[@]}" \
  >"${SOLVER_LOG}" 2>&1 &
SOLVER_PID="$!"
PIDS+=("${SOLVER_PID}")
_wait_for_solver_startup "${SOLVER_PID}" "${SOLVER_LOG}"
hc_source_motion_setup "${MOTION_INSTALL}"
if [[ "${CONTROL_BACKEND}" == motion ]]; then
  setsid /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" -- /usr/bin/python3 -u "${PROJECT_ROOT}/adapters/nodes/motion_teleop_bridge.py" \
    >"${LOG_DIR}/motion_bridge.log" 2>&1 &
  PIDS+=("$!")
fi

_resolve_teleop_cpu() {
  local cpu="${HC_TELEOP_CPU-auto}"
  case "${cpu,,}" in
    off|none|false|"")
      return 0 ;;
    auto)
      if [[ "$(nproc --all 2>/dev/null || echo 1)" -ge 12 ]]; then
        printf '%s' "${HC_SUPPORT_CPUS:-4-5}"
      fi
      return 0 ;;
    1|2|3|4)
      warn "拒绝将 Python 低频状态机节点绑定到实时独占核 CPU ${cpu}，改用支撑核 ${HC_SUPPORT_CPUS:-5}" >&2
      if [[ "$(nproc --all 2>/dev/null || echo 1)" -ge 12 ]]; then
        printf '%s' "${HC_SUPPORT_CPUS:-5}"
      fi
      return 0 ;;
  esac
  printf '%s' "${cpu}"
}

TELEOP_COMMAND=(
  /usr/bin/python3 -u "${PROJECT_ROOT}/adapters/nodes/arm_controller.py"
  --config "${ARM_CONFIG}" --backend "${CONTROL_BACKEND}"
)
TELEOP_CPU="$(_resolve_teleop_cpu)"
if [[ -n "${TELEOP_CPU}" ]]; then
  log "将 VR 遥操作控制节点绑定到 CPU ${TELEOP_CPU}"
  TELEOP_COMMAND=(taskset -c "${TELEOP_CPU}" "${TELEOP_COMMAND[@]}")
fi

log "启动 VR 到标准机器人接口控制节点..."
setsid /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" -- "${TELEOP_COMMAND[@]}" \
  >"${LOG_DIR}/teleop_controller.log" 2>&1 &
PIDS+=("$!")

log "通用控制层已启动，只使用 /action、/observation、/control、/status 标准话题。"
set +e
wait -n "${PIDS[@]}"
status=$?
set -e
if [[ ${status} -ne 0 ]]; then err "子进程异常退出，请检查 ${LOG_DIR}"; fi
exit "${status}"
