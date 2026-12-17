#!/usr/bin/env bash
set -euo pipefail

COMPONENT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${COMPONENT_DIR}/.." && pwd)"
source "${PROJECT_ROOT}/tools/runtime/common_env.sh"
hc_init_runtime_paths "${PROJECT_ROOT}"
source "${PROJECT_ROOT}/tools/runtime/motion_paths.sh"
CONFIG_PATH="${HC_MIDDLEWARE_CONFIG:-${COMPONENT_DIR}/config.yaml}"
LOG_DIR=""
START_MONITOR=true
SERVER_ARGS=()
PIDS=()
_CLEANED=0

log() { echo -e "\033[1;32m[HC-Middleware]\033[0m $*"; }
warn() { echo -e "\033[1;33m[HC-Middleware WARN]\033[0m $*"; }
err() { echo -e "\033[1;31m[HC-Middleware ERR]\033[0m $*" >&2; }

cleanup() {
  if [[ "${_CLEANED}" -eq 1 ]]; then
    return
  fi
  _CLEANED=1
  warn "正在关闭网页、VR 网关和录制进程..."
  hc_stop_pids "${PIDS[@]}"
  log "中间件已退出；硬件驱动和控制适配节点未被触碰。"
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
      CONFIG_PATH="$2"; shift 2 ;;
    --no-monitor)
      START_MONITOR=false; shift ;;
    -h|--help)
      echo "用法: $0 [--config YAML] [--log-dir DIR] [--no-monitor] [--host HOST] [--port PORT]"
      echo "只启动：前端界面、系统配置、ZIP 解算配置导入、VR 网关与录制。"
      _CLEANED=1; exit 0 ;;
    *)
      SERVER_ARGS+=("$1"); shift ;;
  esac
done

if [[ -z "${LOG_DIR}" ]]; then
  LOG_DIR="${HC_TELEOP_RUNTIME_DIR}/middleware_logs/session_$(date +'%Y%m%d_%H%M%S')"
fi
mkdir -p "${LOG_DIR}"
chmod 700 "${LOG_DIR}"
export HC_MIDDLEWARE_LOG_DIR="${LOG_DIR}"

[[ -f "${CONFIG_PATH}" ]] || { err "中间件配置不存在: ${CONFIG_PATH}"; exit 2; }
if [[ ! -d "${HC_TELEOP_DEPS_DIR}/aiohttp" ]] && ! /usr/bin/python3 -c "import aiohttp" 2>/dev/null; then
  err "缺少 aiohttp，请先运行 ${PROJECT_ROOT}/install.sh"
  exit 2
fi

hc_configure_rmw
hc_source_ros_humble "${PROJECT_ROOT}" 1
hc_source_motion_setup "${HC_MOTION_INSTALL}"
hc_setup_pythonpath "${PROJECT_ROOT}"
export HC_RUNTIME_MODE="${HC_RUNTIME_MODE:-simulation}"
hc_resolve_ros_domains "${CONFIG_PATH}"
hc_apply_simulation_domain

log "mode=${HC_RUNTIME_MODE} ROS_DOMAIN_ID=${ROS_DOMAIN_ID} hardware_domain=${HC_HARDWARE_DOMAIN_ID}"
log "配置: ${CONFIG_PATH}"
log "中间件日志目录: ${LOG_DIR}"

MEDIA_TASKSET=()
if command -v taskset >/dev/null 2>&1 && [[ "$(nproc --all 2>/dev/null || echo 1)" -ge 12 ]]; then
  if pgrep -f "[j]oint_driver_redis" >/dev/null 2>&1; then
    DEFAULT_SUPPORT_CPUS="5"
  else
    DEFAULT_SUPPORT_CPUS="4-5"
  fi
  export HC_DATASET_CPUS="${HC_DATASET_CPUS:-7}"
  export HC_MEDIA_CPUS="${HC_MEDIA_CPUS:-8-11}"
  export HC_RECORDING_CPUS="${HC_RECORDING_CPUS:-8-11}"
  export HC_RECORDING_NICE="${HC_RECORDING_NICE:-0}"
  export HC_SUPPORT_CPUS="${HC_SUPPORT_CPUS:-${DEFAULT_SUPPORT_CPUS}}"
  export HC_CONTROL_CPU="${HC_CONTROL_CPU:-3}"
  export HC_CONTROL_NICE="${HC_CONTROL_NICE:--15}"
  export HC_CONTROL_RTPRIO="${HC_CONTROL_RTPRIO:-40}"
  [[ "${HC_MEDIA_CPUS}" != "off" ]] && MEDIA_TASKSET=(taskset -c "${HC_MEDIA_CPUS}")
  log "启用 12 核分区绑核: WebRTC/录制/中间件->CPU ${HC_MEDIA_CPUS}, 控制支撑->CPU ${HC_SUPPORT_CPUS}, 控制主环->CPU ${HC_CONTROL_CPU}"
fi

if [[ "${START_MONITOR}" == true ]]; then
  MONITOR_SCRIPT="${PROJECT_ROOT}/middleware/session_monitor.py"
  if [[ -f "${MONITOR_SCRIPT}" ]]; then
    log "启动遥操作事件记录器..."
    setsid "${MEDIA_TASKSET[@]}" /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" -- /usr/bin/python3 -u "${MONITOR_SCRIPT}" \
      --log-file "${LOG_DIR}/teleop_operations.log" > "${LOG_DIR}/monitor.log" 2>&1 &
    PIDS+=("$!")
  fi
fi

log "启动前端、系统配置、ZIP 导入与 MCAP 录制服务..."
setsid "${MEDIA_TASKSET[@]}" /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" -- /usr/bin/python3 -u "${PROJECT_ROOT}/middleware/server.py" \
  --config "${CONFIG_PATH}" "${SERVER_ARGS[@]}" > >(tee "${LOG_DIR}/middleware.log") 2>&1 &
SERVER_PID="$!"
PIDS+=("${SERVER_PID}")

set +e
wait "${SERVER_PID}"
status=$?
set -e
if [[ ${status} -ne 0 ]]; then
  err "中间件异常退出，状态码 ${status}；请检查 ${LOG_DIR}/middleware.log"
fi
exit "${status}"
