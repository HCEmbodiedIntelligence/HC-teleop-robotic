#!/usr/bin/env bash
set -euo pipefail

COMPONENT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${COMPONENT_DIR}/.." && pwd)"
source "${PROJECT_ROOT}/tools/runtime/common_env.sh"
hc_init_runtime_paths "${PROJECT_ROOT}"
source "${PROJECT_ROOT}/tools/runtime/motion_paths.sh"
CONFIG_PATH="${HC_MIDDLEWARE_CONFIG:-${HC_DEFAULT_MIDDLEWARE_CONFIG}}"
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
  trap '' HUP INT TERM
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

hc_load_cpu_topology "${PROJECT_ROOT}"
log "CPU 隔离策略: 仅使用 systemd slice（不执行用户态 taskset / sched_setaffinity 绑核）"

_HC_JOURNAL_MODE="file"
if hc_stdout_is_journal_stream; then
  _HC_JOURNAL_MODE="systemd"
elif [[ "${HC_JOURNAL_PIPE:-1}" != "0" && -S /run/systemd/journal/socket ]] && command -v systemd-cat >/dev/null 2>&1; then
  _HC_JOURNAL_MODE="pipe"
fi

if [[ "${START_MONITOR}" == true ]]; then
  MONITOR_SCRIPT="${PROJECT_ROOT}/middleware/session_monitor.py"
  if [[ -f "${MONITOR_SCRIPT}" ]]; then
    log "启动遥操作事件记录器..."
    if [[ "${_HC_JOURNAL_MODE}" == "systemd" ]]; then
      setsid /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" --slice hc-background.slice --slice-tag hc-session-mon -- /usr/bin/python3 -u "${MONITOR_SCRIPT}" \
        --log-file "${LOG_DIR}/teleop_operations.log" &
    elif [[ "${_HC_JOURNAL_MODE}" == "pipe" ]]; then
      setsid /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" --slice hc-background.slice --slice-tag hc-session-mon -- /usr/bin/python3 -u "${MONITOR_SCRIPT}" \
        --log-file "${LOG_DIR}/teleop_operations.log" > >(trap '' HUP INT TERM; exec tee --output-error=warn >(trap '' HUP INT TERM; exec systemd-cat -t hc-session-monitor) >/dev/null 2>/dev/null) 2>&1 &
    else
      setsid /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" --slice hc-background.slice --slice-tag hc-session-mon -- /usr/bin/python3 -u "${MONITOR_SCRIPT}" \
        --log-file "${LOG_DIR}/teleop_operations.log" > "${LOG_DIR}/monitor.log" 2>&1 &
    fi
    PIDS+=("$!")
  fi
fi

log "启动前端、系统配置、ZIP 导入与 MCAP 录制服务 (journal=${_HC_JOURNAL_MODE})..."
if [[ "${_HC_JOURNAL_MODE}" == "systemd" ]]; then
  setsid /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" --slice hc-media.slice --slice-tag hc-middleware -- /usr/bin/python3 -u "${PROJECT_ROOT}/middleware/server.py" \
    --config "${CONFIG_PATH}" "${SERVER_ARGS[@]}" > >(trap '' HUP INT TERM; exec sed -u -E 's/(\[auth\] LAN session token[^:]*:[[:space:]]*).*/\1[REDACTED]/') 2>&1 &
elif [[ "${_HC_JOURNAL_MODE}" == "pipe" ]]; then
  setsid /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" --slice hc-media.slice --slice-tag hc-middleware -- /usr/bin/python3 -u "${PROJECT_ROOT}/middleware/server.py" \
    --config "${CONFIG_PATH}" "${SERVER_ARGS[@]}" > >(trap '' HUP INT TERM; exec tee --output-error=warn >(trap '' HUP INT TERM; sed -u -E 's/(\[auth\] LAN session token[^:]*:[[:space:]]*).*/\1[REDACTED]/' | systemd-cat -t hc-middleware) /dev/null 2>/dev/null) 2>&1 &
else
  setsid /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/process_supervisor.py" --parent "$$" --slice hc-media.slice --slice-tag hc-middleware -- /usr/bin/python3 -u "${PROJECT_ROOT}/middleware/server.py" \
    --config "${CONFIG_PATH}" "${SERVER_ARGS[@]}" > >(trap '' HUP INT TERM; exec tee --output-error=warn "${LOG_DIR}/middleware.log" /dev/null 2>/dev/null) 2>&1 &
fi
SERVER_PID="$!"
PIDS+=("${SERVER_PID}")

set +e
wait "${SERVER_PID}"
status=$?
set -e
if [[ ${status} -ne 0 ]]; then
  if [[ "${_HC_JOURNAL_MODE}" == "file" ]]; then
    err "中间件异常退出，状态码 ${status}；请检查 ${LOG_DIR}/middleware.log"
  else
    err "中间件异常退出，状态码 ${status}；请运行 journalctl -t hc-middleware -n 100 查看系统日志"
  fi
fi
exit "${status}"
