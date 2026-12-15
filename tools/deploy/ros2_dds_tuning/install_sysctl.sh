#!/usr/bin/env bash
set -euo pipefail

if [[ "$(id -u)" -ne 0 ]]; then
  echo "Usage: sudo bash tools/deploy/ros2_dds_tuning/install_sysctl.sh" >&2
  exit 1
fi

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SRC="${SCRIPT_DIR}/10-hc-ros2-dds.conf"
DEST="/etc/sysctl.d/10-hc-ros2-dds.conf"

cp "${SRC}" "${DEST}"
chmod 644 "${DEST}"
sysctl -p "${DEST}"
echo "Verified kernel DDS sysctls:"
sysctl net.core.rmem_max net.core.rmem_default net.core.wmem_max net.core.wmem_default net.ipv4.ipfrag_time net.ipv4.ipfrag_high_thresh
