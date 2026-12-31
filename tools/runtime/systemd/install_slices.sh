#!/usr/bin/env bash
# Render or install Linux systemd cgroup v2 slices from tools/runtime/cpu_topology.env
# (or runtime/cpu_topology.local.env) so the kernel enforces CPU isolation with zero
# user-space /proc polling overhead.
#
# Usage:
#   ./tools/runtime/systemd/install_slices.sh --dry-run
#   ./tools/runtime/systemd/install_slices.sh --render-dir /tmp/hc-slices
#   sudo ./tools/runtime/systemd/install_slices.sh --apply [--fence-system] [--allow-degraded] [--allow-user USER | --no-allow-user] [--service-unit UNIT]
#   sudo ./tools/runtime/systemd/install_slices.sh --unfence
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../../.." && pwd)"
if [[ "${EUID}" -eq 0 ]]; then
  PYTHON_BIN="/usr/bin/python3"
else
  PYTHON_BIN="${HC_CI_PYTHON:-/usr/bin/python3}"
fi
if [[ ! -x "${PYTHON_BIN}" ]]; then
  PYTHON_BIN="$(command -v python3)"
fi

MODE=""
MODE_FLAG=""
RENDER_DIR=""
FENCE_SYSTEM=0
ALLOW_DEGRADED=0
PRESERVE_SITE_UNITS=0
ALLOW_USER=""
NO_ALLOW_USER=0
SERVICE_UNITS=()
if [[ "${EUID}" -eq 0 ]]; then
  SYSTEMCTL_BIN="systemctl"
  VISUDO_BIN="visudo"
  INSTALL_ROOT=""
  ONLINE_CPUS_OVERRIDE=""
else
  SYSTEMCTL_BIN="${HC_INSTALL_SYSTEMCTL_BIN:-systemctl}"
  VISUDO_BIN="${HC_INSTALL_VISUDO_BIN:-visudo}"
  INSTALL_ROOT="${HC_INSTALL_ROOT:-}"
  ONLINE_CPUS_OVERRIDE="${HC_INSTALL_ONLINE_CPUS:-}"
fi

_set_mode() {
  local next_mode="$1"
  local next_flag="$2"
  if [[ -n "${MODE}" && "${MODE}" != "${next_mode}" ]]; then
    echo "ERROR: conflicting mode flags: cannot combine ${MODE_FLAG} with ${next_flag}" >&2
    exit 2
  fi
  MODE="${next_mode}"
  MODE_FLAG="${next_flag}"
}

_render_service_dropin_body() {
  cat <<'EOF'
# Managed by HC-teleop-robotic tools/runtime/systemd/install_slices.sh
# systemd services ignore /etc/security/limits.d; grant RTPRIO/NICE and allow
# hc-move-to-slice sudo transitions for child workers.
[Service]
LimitRTPRIO=60:80
LimitNICE=-20
NoNewPrivileges=no
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run)
      _set_mode "dry-run" "--dry-run"; shift ;;
    --render-dir)
      [[ $# -ge 2 && -n "$2" ]] || { echo "ERROR: --render-dir requires a directory" >&2; exit 2; }
      _set_mode "render" "--render-dir"; RENDER_DIR="$2"; shift 2 ;;
    --apply)
      _set_mode "apply" "--apply"; RENDER_DIR=""; shift ;;
    --fence-system)
      FENCE_SYSTEM=1; shift ;;
    --unfence)
      _set_mode "unfence" "--unfence"; RENDER_DIR=""; shift ;;
    --preserve-site-units)
      PRESERVE_SITE_UNITS=1; shift ;;
    --allow-degraded)
      ALLOW_DEGRADED=1; shift ;;
    --allow-user)
      [[ $# -ge 2 && -n "$2" ]] || { echo "ERROR: --allow-user requires a username" >&2; exit 2; }
      ALLOW_USER="$2"; NO_ALLOW_USER=0; shift 2 ;;
    --no-allow-user)
      NO_ALLOW_USER=1; ALLOW_USER=""; shift ;;
    --service-unit)
      [[ $# -ge 2 && -n "$2" ]] || { echo "ERROR: --service-unit requires a systemd .service unit name" >&2; exit 2; }
      SERVICE_UNITS+=("$2"); shift 2 ;;
    -h|--help)
      sed -n '2,10p' "${BASH_SOURCE[0]}"
      exit 0 ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2 ;;
  esac
done

if [[ -z "${MODE}" ]]; then
  MODE="dry-run"
fi

# Validate all --service-unit and --allow-user arguments BEFORE touching any files.
if [[ ${#SERVICE_UNITS[@]} -gt 0 ]]; then
  for _svc_unit in "${SERVICE_UNITS[@]}"; do
    if [[ ! "${_svc_unit}" =~ ^[A-Za-z0-9@_.-]+\.service$ || "${_svc_unit}" == *".."* ]]; then
      echo "ERROR: invalid systemd service unit name for --service-unit: ${_svc_unit}" >&2
      exit 2
    fi
  done
fi

if [[ "${MODE}" == "apply" && "${NO_ALLOW_USER}" -eq 0 && -z "${ALLOW_USER}" && -n "${SUDO_USER:-}" && "${SUDO_USER}" != "root" ]]; then
  ALLOW_USER="${SUDO_USER}"
fi
if [[ -n "${ALLOW_USER}" ]]; then
  if [[ ! "${ALLOW_USER}" =~ ^[a-z_][a-z0-9_-]{0,31}$ ]]; then
    echo "ERROR: invalid username for --allow-user: ${ALLOW_USER}" >&2
    exit 2
  fi
fi

if [[ "${EUID}" -eq 0 ]]; then
  export PYTHONPATH="${PROJECT_ROOT}"
else
  export PYTHONPATH="${PROJECT_ROOT}${PYTHONPATH:+:${PYTHONPATH}}"
fi

if [[ "${MODE}" == "unfence" ]]; then
  if [[ -z "${INSTALL_ROOT}" && "${EUID}" -ne 0 ]]; then
    echo "ERROR: --unfence requires root privileges (use sudo)" >&2
    exit 1
  fi
  if ! command -v "${SYSTEMCTL_BIN}" >/dev/null 2>&1; then
    echo "ERROR: ${SYSTEMCTL_BIN} not found" >&2
    exit 1
  fi
  for _fenced_unit in user.slice system.slice; do
    "${SYSTEMCTL_BIN}" set-property --runtime "${_fenced_unit}" "AllowedCPUs="
    echo "Cleared runtime AllowedCPUs fence on ${_fenced_unit}."
  done
  exit 0
fi

if [[ "${MODE}" == "dry-run" ]]; then
  "${PYTHON_BIN}" - "${PROJECT_ROOT}" "${ONLINE_CPUS_OVERRIDE}" <<'PY'
import sys
from pathlib import Path
from tools.runtime.cpu_topology import parse_cpu_list
from tools.runtime.process_policy import plan_systemd_slices

online = parse_cpu_list(sys.argv[2]) if sys.argv[2].strip() else None
plan = plan_systemd_slices(repo_root=Path(sys.argv[1]), online_cpus=online)
for warn in plan.warnings:
    print(f"WARNING: {warn}", file=sys.stderr)
for name, body in sorted(plan.units.items()):
    print(f"=== {name} ===")
    print(body.rstrip())
    print()
PY
  if [[ ${#SERVICE_UNITS[@]} -gt 0 ]]; then
    for _svc_unit in "${SERVICE_UNITS[@]}"; do
      printf '=== %s.d/10-hc-rt-limits.conf ===\n' "${_svc_unit}"
      _render_service_dropin_body
      printf '\n'
    done
  fi
  exit 0
fi

if [[ "${MODE}" == "render" ]]; then
  TARGET_DIR="${RENDER_DIR}"
else
  TARGET_DIR="${INSTALL_ROOT}/etc/systemd/system"
fi
if [[ "${MODE}" == "apply" && -z "${INSTALL_ROOT}" && "${EUID}" -ne 0 ]]; then
  echo "ERROR: --apply requires root privileges (use sudo or --render-dir)" >&2
  exit 1
fi
if [[ "${MODE}" == "apply" && -n "${ALLOW_USER}" && -z "${INSTALL_ROOT}" ]] && ! id -u "${ALLOW_USER}" >/dev/null 2>&1; then
  echo "ERROR: user does not exist: ${ALLOW_USER}" >&2
  exit 2
fi

# Validate host online CPUs against min_cores and slice pools BEFORE touching
# /etc/systemd/system/ or calling systemctl (prevents nonexistent AllowedCPUs
# or fencing user.slice/system.slice down to a single CPU on <12-core hosts).
SAFE_CPUS="$("${PYTHON_BIN}" - "${PROJECT_ROOT}" "${MODE}" "${FENCE_SYSTEM}" "${ALLOW_DEGRADED}" "${ONLINE_CPUS_OVERRIDE}" <<'PY'
import sys
from pathlib import Path
from tools.runtime.cpu_topology import format_cpu_set, parse_cpu_list
from tools.runtime.process_policy import plan_systemd_slices

repo_root = Path(sys.argv[1])
mode = sys.argv[2]
fence_system = sys.argv[3] == "1"
allow_degraded = sys.argv[4] == "1"
online = parse_cpu_list(sys.argv[5]) if sys.argv[5].strip() else None
plan = plan_systemd_slices(repo_root=repo_root, online_cpus=online)

for warn in plan.warnings:
    print(f"WARNING: {warn}", file=sys.stderr)

if mode == "apply":
    if not plan.enough_cores:
        if fence_system:
            print(
                f"ERROR: refusing --apply --fence-system: {plan.fence_reason}. "
                "Run `python3 tools/diagnostics/auto_tune_hardware.py --write-local` on >=8-core hosts "
                "or omit --fence-system and pass --allow-degraded for unpinned slices.",
                file=sys.stderr,
            )
            raise SystemExit(1)
        if not allow_degraded:
            print(
                f"ERROR: refusing --apply: online CPUs ({len(plan.online_cpus)}: "
                f"{format_cpu_set(set(plan.online_cpus)) or '<none>'}) < HC_TOPOLOGY_MIN_CORES={plan.min_cores}. "
                "Run `python3 tools/diagnostics/auto_tune_hardware.py --write-local` first, "
                "or pass --allow-degraded to install unpinned slices (CPUWeight/IOWeight only).",
                file=sys.stderr,
            )
            raise SystemExit(1)
    if plan.empty_slices:
        print(
            f"ERROR: refusing --apply: slice(s) have no online CPUs after clipping to "
            f"{format_cpu_set(set(plan.online_cpus)) or '<none>'}: {', '.join(plan.empty_slices)}. "
            "Update cpu_topology.local.env (or run auto_tune_hardware.py --write-local) before applying.",
            file=sys.stderr,
        )
        raise SystemExit(1)
    if fence_system and not plan.fence_safe:
        print(
            f"ERROR: refusing --apply --fence-system: {plan.fence_reason}.",
            file=sys.stderr,
        )
        raise SystemExit(1)

print(format_cpu_set(set(plan.safe_system_cpus)))
PY
)"

mkdir -p "${TARGET_DIR}"
"${PYTHON_BIN}" - "${PROJECT_ROOT}" "${TARGET_DIR}" "${ONLINE_CPUS_OVERRIDE}" "${PRESERVE_SITE_UNITS}" <<'PY'
import sys
from pathlib import Path
from tools.runtime.cpu_topology import parse_cpu_list
from tools.runtime.process_policy import render_systemd_slice_units

repo_root = Path(sys.argv[1])
target_dir = Path(sys.argv[2])
online = parse_cpu_list(sys.argv[3]) if sys.argv[3].strip() else None
units = render_systemd_slice_units(repo_root=repo_root, online_cpus=online)
for name, body in sorted(units.items()):
    dest = target_dir / name
    if sys.argv[4] == "1" and (dest.exists() or dest.is_symlink()):
        print(f"Preserved {dest}")
        continue
    if dest.is_symlink():
        raise SystemExit(f"Refusing to overwrite symlink {dest}")
    dest.write_text(body, encoding="utf-8")
    print(f"Wrote {dest}")
PY

if [[ ${#SERVICE_UNITS[@]} -gt 0 ]]; then
  for _svc_unit in "${SERVICE_UNITS[@]}"; do
    _dropin_dir="${TARGET_DIR}/${_svc_unit}.d"
    _dropin_dst="${_dropin_dir}/10-hc-rt-limits.conf"
    mkdir -p "${_dropin_dir}"
    if [[ "${PRESERVE_SITE_UNITS}" == 1 && ( -e "${_dropin_dst}" || -L "${_dropin_dst}" ) ]]; then
      echo "Preserved ${_dropin_dst}"
      continue
    fi
    [[ ! -L "${_dropin_dst}" ]] || { echo "Refusing to overwrite symlink ${_dropin_dst}" >&2; exit 1; }
    _render_service_dropin_body > "${_dropin_dst}"
    chmod 0644 "${_dropin_dst}"
    echo "Installed ${_dropin_dst}"
  done
fi

if [[ "${MODE}" == "apply" ]]; then
  # Install locked-down PID-to-slice mover helper so runtime launchers and spawned
  # Python workers (control-actor, solver, recorder, artifact worker) can enter
  # hc-*.slice cleanly without running as root.
  HELPER_SRC="${SCRIPT_DIR}/hc-move-to-slice"
  HELPER_DST="${INSTALL_ROOT}/usr/local/libexec/hc-move-to-slice"
  if [[ -f "${HELPER_SRC}" ]]; then
    mkdir -p "$(dirname -- "${HELPER_DST}")"
    install -m 0755 "${HELPER_SRC}" "${HELPER_DST}"
    if [[ -z "${INSTALL_ROOT}" ]]; then
      chown root:root "${HELPER_DST}"
    fi
    echo "Installed ${HELPER_DST}"
  fi

  if [[ -n "${ALLOW_USER}" ]]; then
    SUDOERS_DIR="${INSTALL_ROOT}/etc/sudoers.d"
    SUDOERS_DST="${SUDOERS_DIR}/hc-teleop-slices"
    mkdir -p "${SUDOERS_DIR}"
    SUDOERS_TMP="$(mktemp "${SUDOERS_DIR}/.hc-teleop-slices.XXXXXX")"
    cat > "${SUDOERS_TMP}" <<EOF
# Managed by HC-teleop-robotic tools/runtime/systemd/install_slices.sh
# Allows ${ALLOW_USER} to move only their own PIDs into hc-*.slice via locked-down helper.
Defaults!/usr/local/libexec/hc-move-to-slice env_reset, secure_path="/usr/sbin:/usr/bin:/sbin:/bin"
${ALLOW_USER} ALL=(root) NOPASSWD: /usr/local/libexec/hc-move-to-slice
EOF
    chmod 0440 "${SUDOERS_TMP}"
    if command -v "${VISUDO_BIN}" >/dev/null 2>&1; then
      if ! "${VISUDO_BIN}" -cf "${SUDOERS_TMP}" >/dev/null 2>&1; then
        rm -f -- "${SUDOERS_TMP}"
        echo "ERROR: visudo validation failed for ${SUDOERS_DST}" >&2
        exit 1
      fi
    fi
    if [[ -z "${INSTALL_ROOT}" ]]; then
      chown root:root "${SUDOERS_TMP}"
    fi
    mv -f -- "${SUDOERS_TMP}" "${SUDOERS_DST}"
    echo "Installed ${SUDOERS_DST} (user=${ALLOW_USER})"

    LIMITS_DIR="${INSTALL_ROOT}/etc/security/limits.d"
    LIMITS_DST="${LIMITS_DIR}/99-hc-teleop-rt.conf"
    mkdir -p "${LIMITS_DIR}"
    cat > "${LIMITS_DST}" <<EOF
# Managed by HC-teleop-robotic tools/runtime/systemd/install_slices.sh
# Allow SCHED_FIFO (up to 80) and negative nice inside hc-rt.slice without running as root.
${ALLOW_USER} - rtprio 80
${ALLOW_USER} - nice -20
EOF
    chmod 0644 "${LIMITS_DST}"
    echo "Installed ${LIMITS_DST} (rtprio=80, nice=-20 for ${ALLOW_USER}; re-login if ulimit -r is 0)"
    if [[ ${#SERVICE_UNITS[@]} -eq 0 ]]; then
      echo "Note: systemd .service units ignore /etc/security/limits.d; pass --service-unit <unit>.service (or set LimitRTPRIO=80, LimitNICE=-20, NoNewPrivileges=no in the unit)."
    fi
  fi

  if command -v "${SYSTEMCTL_BIN}" >/dev/null 2>&1; then
    "${SYSTEMCTL_BIN}" daemon-reload
    echo "Reloaded systemd daemon."
    "${SYSTEMCTL_BIN}" start hc-rt.slice hc-support.slice hc-media.slice hc-background.slice
    echo "Activated hc-rt.slice, hc-support.slice, hc-media.slice, hc-background.slice."
    if [[ "${FENCE_SYSTEM}" -eq 1 && -n "${SAFE_CPUS}" ]]; then
      # Protect external HC_X1 1 kHz EtherCAT / Marvin RT drivers AND any already-running
      # HC teleop RT solvers/control workers before fencing user.slice / system.slice so
      # they are never evicted off RT cores.
      _ext_rt_pids=""
      _proc_root="/proc"
      _mover_bin="${INSTALL_ROOT}/usr/local/libexec/hc-move-to-slice"
      if [[ -z "${INSTALL_ROOT}" ]]; then
        _ext_rt_pids="$(
          {
            pgrep -f '[j]oint_driver_redis|(^|/|[[:space:]])[t]est_redis([[:space:]]|$)|[h]c_tj_marvin_bridge|[h]c_x1_joint_command_smoother|[h]umanoid_motion_control_node|[h]umanoid_driver_runtime_node|[c]ontroller_v2_3_ros2_cpp|[c]ontrol_v2_3_ros2\.py|[o]penarmx_hc_robot_adapter' 2>/dev/null || true
            for _comm in /proc/[0-9]*/task/[0-9]*/comm; do
              [[ -r "${_comm}" ]] || continue
              _tcomm=""
              { read -r _tcomm < "${_comm}"; } 2>/dev/null || continue
              if [[ "${_tcomm}" == "control-actor" ]]; then
                _pid_seg="${_comm#/proc/}"
                printf '%s\n' "${_pid_seg%%/*}"
              fi
            done
          } | sort -u
        )"
      elif [[ -n "${HC_INSTALL_EXT_RT_PIDS:-}" ]]; then
        _ext_rt_pids="${HC_INSTALL_EXT_RT_PIDS}"
        _proc_root="${HC_INSTALL_PROC_ROOT:-/proc}"
        _mover_bin="${HC_INSTALL_MOVER_BIN:-${_mover_bin}}"
      fi
      if [[ -n "${_ext_rt_pids}" ]]; then
        for _rt_pid in ${_ext_rt_pids}; do
          [[ -r "${_proc_root}/${_rt_pid}/cgroup" ]] || continue
          if grep -qE '(^|/)hc-rt\.slice(/|$)' "${_proc_root}/${_rt_pid}/cgroup" 2>/dev/null; then
            continue
          fi
          if [[ -x "${_mover_bin}" ]]; then
            if env -u SUDO_UID "${_mover_bin}" hc-rt.slice "${_rt_pid}" "hc-ext-rt" </dev/null >/dev/null 2>&1; then
              echo "Moved external RT driver PID ${_rt_pid} into hc-rt.slice before fencing system slices."
            elif [[ ! -d "${_proc_root}/${_rt_pid}" ]]; then
              continue
            else
              echo "ERROR: failed to move external HC_X1 RT driver PID ${_rt_pid} into hc-rt.slice; refusing --fence-system to avoid evicting it off RT cores." >&2
              exit 1
            fi
          else
            echo "ERROR: external HC_X1 RT driver PID ${_rt_pid} is running outside hc-rt.slice and ${_mover_bin} is unavailable; refusing --fence-system." >&2
            exit 1
          fi
        done
      fi
      for _fenced_unit in user.slice system.slice; do
        "${SYSTEMCTL_BIN}" set-property --runtime "${_fenced_unit}" "AllowedCPUs=${SAFE_CPUS}"
        echo "Applied runtime AllowedCPUs=${SAFE_CPUS} to ${_fenced_unit}."
      done
      echo "Tip: run 'sudo $0 --unfence' anytime to clear runtime AllowedCPUs fences on user.slice/system.slice."
    fi
  else
    echo "WARNING: ${SYSTEMCTL_BIN} not found; slice files written to ${TARGET_DIR} only." >&2
  fi
fi
