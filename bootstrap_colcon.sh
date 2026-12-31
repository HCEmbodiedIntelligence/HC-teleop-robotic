#!/usr/bin/env bash
# Optional motion workspace; the main middleware/install.sh remain unchanged.
set -euo pipefail
PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${PROJECT_ROOT}/tools/runtime/motion_paths.sh"
MODE="${1:-build}"
if [[ "${MODE}" == --help || "${MODE}" == -h ]]; then
  echo 'Usage: ./bootstrap_colcon.sh [deps|build|test]'; exit 0
fi
[[ "${MODE}" == deps || "${MODE}" == build || "${MODE}" == test ]] || { echo "Unknown mode: ${MODE}" >&2; exit 2; }
[[ -f /opt/ros/humble/setup.bash ]] || { echo 'ROS 2 Humble is required.' >&2; exit 2; }
set +u
source /opt/ros/humble/setup.bash
set -u
export PATH="/usr/bin:${PATH}"
export COLCON_DEFAULTS_FILE="${PROJECT_ROOT}/colcon_defaults.yaml"
PACKAGES=(humanoid_motion_interfaces humanoid_motion_server)
SOURCE="${PROJECT_ROOT}/src/humanoid_motion_server"
INTERFACES="${PROJECT_ROOT}/src/humanoid_motion_interfaces"
if [[ ! -f "${SOURCE}/package.xml" || ! -f "${INTERFACES}/package.xml" ]]; then
  git -C "${PROJECT_ROOT}" submodule update --init -- src/humanoid_motion_interfaces src/humanoid_motion_server
fi
# The unified source owns its pinned SDK dependencies. Do not apply patches for
# the older HC snapshot to a different upstream tree or mutate it during builds.
MOTION_BUILD="${HC_MOTION_BUILD:-${PROJECT_ROOT}/build_motion}"
MOTION_INSTALL="${HC_MOTION_INSTALL:-${PROJECT_ROOT}/install_motion}"
MOTION_LOG="${HC_MOTION_LOG:-${PROJECT_ROOT}/log_motion}"

# ROS 2 Humble rosidl_adapt_interfaces uses CMake file(STRINGS ...) on the
# generated .idls list, which strips non-ASCII UTF-8 bytes from build/install
# paths (e.g. a Chinese checkout directory name). When build/install paths
# contain non-ASCII bytes, build in a real ASCII cache directory and symlink
# runtime/motion/{build,install} to it so all repo scripts find them unchanged.
if LC_ALL=C test -n "$(printf '%s%s' "${MOTION_BUILD}" "${MOTION_INSTALL}" | tr -d '\000-\177')"; then
  _ws_hash="$(printf '%s' "${PROJECT_ROOT}" | sha256sum | cut -c1-12)"
  _ws_cache="${XDG_CACHE_HOME:-${HOME}/.cache}/hc-motion-ws/ws_${_ws_hash}"
  mkdir -p "${_ws_cache}/build" "${_ws_cache}/install" "${_ws_cache}/log"
  mkdir -p "$(dirname -- "${MOTION_BUILD}")" "$(dirname -- "${MOTION_INSTALL}")"
  if [[ -d "${MOTION_BUILD}" && ! -L "${MOTION_BUILD}" ]]; then rm -rf -- "${MOTION_BUILD}"; fi
  if [[ -d "${MOTION_INSTALL}" && ! -L "${MOTION_INSTALL}" ]]; then rm -rf -- "${MOTION_INSTALL}"; fi
  ln -sfn "${_ws_cache}/build" "${MOTION_BUILD}"
  ln -sfn "${_ws_cache}/install" "${MOTION_INSTALL}"
  MOTION_BUILD="${_ws_cache}/build"
  MOTION_INSTALL="${_ws_cache}/install"
  MOTION_LOG="${_ws_cache}/log"
fi
if [[ "${MODE}" == deps ]]; then
  # Upstream bundled full-stack launches are optional, not built in this branch.
  rosdep install --from-paths "${INTERFACES}" "${SOURCE}" \
    --ignore-src --skip-keys 'humanoid_driver_runtime teleop_vr_recv' -r -y
  exit
fi
if [[ "${MODE}" == build ]]; then
  verify=(/usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/verify_checkout.py" --root "${PROJECT_ROOT}")
  before="$("${verify[@]}")"
  colcon --log-base "${MOTION_LOG}" build \
    --base-paths "${SOURCE}" "${INTERFACES}" --packages-select "${PACKAGES[@]}" \
    --build-base "${MOTION_BUILD}" --install-base "${MOTION_INSTALL}"
  [[ "${before}" == "$("${verify[@]}")" ]] || { echo "Checkout changed during build" >&2; exit 1; }
  "${verify[@]}" --stamp-built-motion "${MOTION_INSTALL}"
else
  [[ -f "${MOTION_INSTALL}/setup.bash" ]] || { echo 'Run ./bootstrap_colcon.sh build first.' >&2; exit 2; }
  set +u
  source "${MOTION_INSTALL}/setup.bash"
  set -u
  colcon --log-base "${MOTION_LOG}" test \
    --base-paths "${SOURCE}" "${INTERFACES}" --packages-select "${PACKAGES[@]}" \
    --build-base "${MOTION_BUILD}" --install-base "${MOTION_INSTALL}"
  colcon test-result --test-result-base "${MOTION_BUILD}" --verbose
fi
