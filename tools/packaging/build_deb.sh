#!/usr/bin/env bash
# Build a distributable Debian (.deb) package for HC-teleop-robotic.
#
# Installs the runtime code, tracked robot profiles, compiled C++17 native
# extensions, relocated colcon motion workspace (`install_motion`), optional
# bundled Python dependencies (`.deps`), systemd service template, and
# `PACKAGE_MANIFEST.json` into a read-only prefix (default: /opt/hc-teleop-robotic).
#
# Usage:
#   ./tools/packaging/build_deb.sh [options]
#
# Options:
#   --output-dir DIR        Output directory for the .deb (default: dist)
#   --version VER           Debian package version (default: 2.0.0+<date>.<sha>)
#   --prefix PATH           Install prefix inside .deb (default: /opt/hc-teleop-robotic)
#   --service-user USER     User in hc-teleop.service (default: niic)
#   --service-home DIR      Explicit service home (default: passwd home of --service-user)
#   --with-deps             Bundle .deps/ for offline installs (default if .deps exists)
#   --without-deps          Omit .deps/ (thin package; target must provide deps)
#   --compression TYPE      dpkg-deb compression: auto|zstd|gzip (default: auto)
#   --build-native          Run tools/build_native.sh before packaging
#   --build-motion          Run bootstrap_colcon.sh build before packaging
#   --allow-missing-native  Allow packaging without compiled C++/motion binaries (CI/test only)
#   -h, --help              Show this help
set -euo pipefail
umask 022

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"

OUTPUT_DIR="${PROJECT_ROOT}/dist"
VERSION=""
PREFIX="/opt/hc-teleop-robotic"
SERVICE_USER="niic"
SERVICE_HOME=""
WITH_DEPS="auto"
COMPRESSION="auto"
DO_BUILD_NATIVE=0
DO_BUILD_MOTION=0
ALLOW_MISSING_NATIVE=0
PKG_NAME="hc-teleop-robotic"

usage() {
  sed -n '2,24p' "${BASH_SOURCE[0]}"
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --output-dir)
      [[ $# -ge 2 ]] || { echo "ERROR: --output-dir requires a path" >&2; exit 2; }
      OUTPUT_DIR="$2"; shift 2 ;;
    --version)
      [[ $# -ge 2 ]] || { echo "ERROR: --version requires a value" >&2; exit 2; }
      VERSION="$2"; shift 2 ;;
    --prefix)
      [[ $# -ge 2 ]] || { echo "ERROR: --prefix requires a path" >&2; exit 2; }
      PREFIX="$2"; shift 2 ;;
    --service-home)
      [[ $# -ge 2 && -n "$2" && "$2" != / ]] || { echo "ERROR: --service-home requires a path" >&2; exit 2; }
      SERVICE_HOME="${2%/}"; shift 2 ;;
    --service-user)
      [[ $# -ge 2 ]] || { echo "ERROR: --service-user requires a username" >&2; exit 2; }
      SERVICE_USER="$2"; shift 2 ;;
    --with-deps)
      WITH_DEPS="yes"; shift ;;
    --without-deps)
      WITH_DEPS="no"; shift ;;
    --compression)
      [[ $# -ge 2 ]] || { echo "ERROR: --compression requires zstd|gzip|auto" >&2; exit 2; }
      COMPRESSION="$2"; shift 2 ;;
    --build-native)
      DO_BUILD_NATIVE=1; shift ;;
    --build-motion)
      DO_BUILD_MOTION=1; shift ;;
    --allow-missing-native)
      ALLOW_MISSING_NATIVE=1; shift ;;
    -h|--help)
      usage; exit 0 ;;
    *)
      echo "ERROR: unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

if [[ -n "${SERVICE_HOME}" ]] && [[ ! "${SERVICE_HOME}" =~ ^/[A-Za-z0-9_./+-]+$ || "${SERVICE_HOME}" == *".."* || "${SERVICE_HOME}" == /root ]]; then
  echo "ERROR: invalid --service-home: ${SERVICE_HOME}" >&2
  exit 2
fi
if [[ ! "${PREFIX}" =~ ^/[A-Za-z0-9_./+-]+$ || "${PREFIX}" == *".."* ]]; then
  echo "ERROR: invalid --prefix: ${PREFIX}" >&2
  exit 2
fi
PREFIX="${PREFIX%/}"
if [[ "${SERVICE_USER}" == root || ! "${SERVICE_USER}" =~ ^[a-z_][a-z0-9_-]{0,31}$ ]]; then
  echo "ERROR: invalid --service-user: ${SERVICE_USER}" >&2
  exit 2
fi

if ! command -v dpkg-deb >/dev/null 2>&1; then
  echo "ERROR: dpkg-deb not found; install dpkg-dev/dpkg first." >&2
  exit 1
fi

ARCH="$(dpkg --print-architecture 2>/dev/null || uname -m)"
case "${ARCH}" in
  x86_64) ARCH="amd64" ;;
  aarch64) ARCH="arm64" ;;
esac

if [[ "${DO_BUILD_NATIVE}" -eq 1 ]]; then
  echo "[build_deb] Building C++17 native extensions..."
  bash "${PROJECT_ROOT}/tools/build_native.sh"
fi
if [[ "${DO_BUILD_MOTION}" -eq 1 ]]; then
  echo "[build_deb] Building ROS 2 motion workspace..."
  bash "${PROJECT_ROOT}/bootstrap_colcon.sh" build
fi

MAIN_COMMIT="unknown"
MOTION_SERVER_COMMIT="unknown"
MOTION_IFACE_COMMIT="unknown"
if [[ -e "${PROJECT_ROOT}/.git" ]]; then
  MAIN_COMMIT="$(git -C "${PROJECT_ROOT}" rev-parse HEAD 2>/dev/null || echo unknown)"
  if [[ -e "${PROJECT_ROOT}/src/humanoid_motion_server/.git" ]]; then
    MOTION_SERVER_COMMIT="$(git -C "${PROJECT_ROOT}/src/humanoid_motion_server" rev-parse HEAD 2>/dev/null || echo unknown)"
  else
    MOTION_SERVER_COMMIT="$(git -C "${PROJECT_ROOT}" ls-tree HEAD src/humanoid_motion_server 2>/dev/null | awk '{print $3}' || echo unknown)"
    [[ -n "${MOTION_SERVER_COMMIT}" ]] || MOTION_SERVER_COMMIT="unknown"
  fi
  if [[ -e "${PROJECT_ROOT}/src/humanoid_motion_interfaces/.git" ]]; then
    MOTION_IFACE_COMMIT="$(git -C "${PROJECT_ROOT}/src/humanoid_motion_interfaces" rev-parse HEAD 2>/dev/null || echo unknown)"
  else
    MOTION_IFACE_COMMIT="$(git -C "${PROJECT_ROOT}" ls-tree HEAD src/humanoid_motion_interfaces 2>/dev/null | awk '{print $3}' || echo unknown)"
    [[ -n "${MOTION_IFACE_COMMIT}" ]] || MOTION_IFACE_COMMIT="unknown"
  fi
fi

if [[ -z "${VERSION}" ]]; then
  SHORT_SHA="${MAIN_COMMIT:0:8}"
  [[ "${SHORT_SHA}" =~ ^[0-9a-fA-F]+$ ]] || SHORT_SHA="local"
  VERSION="2.0.0+$(date -u +%Y%m%d).${SHORT_SHA}"
fi
if [[ ! "${VERSION}" =~ ^[0-9][A-Za-z0-9.+:~-]*$ ]]; then
  echo "ERROR: invalid Debian version string: ${VERSION}" >&2
  exit 2
fi

EXT_SUFFIX="$(/usr/bin/python3-config --extension-suffix 2>/dev/null || /usr/bin/python3 -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX") or ".so")')"
HOST_ARCH="$(uname -m | tr '[:upper:]' '[:lower:]')"
NATIVE_EXPECTED=(
  "adapters/v23/cpp/build/controller_v2_3_ros2_cpp"
  "adapters/v23/src/_v23_ik_cpp${EXT_SUFFIX}"
  "adapters/core/_arm_teleop_math_cpp${EXT_SUFFIX}"
  "adapters/core/_collision_guard_cpp${EXT_SUFFIX}"
  "middleware/core/media/_rtp_fec_cpp${EXT_SUFFIX}"
  "middleware/core/recording/_recording_cdr_cpp${EXT_SUFFIX}"
)

MOTION_INSTALL_SRC=""
if [[ -d "${PROJECT_ROOT}/runtime/motion/install" ]]; then
  MOTION_INSTALL_SRC="${PROJECT_ROOT}/runtime/motion/install"
elif [[ -d "${PROJECT_ROOT}/install_motion" ]]; then
  MOTION_INSTALL_SRC="${PROJECT_ROOT}/install_motion"
fi

if [[ "${ALLOW_MISSING_NATIVE}" -eq 0 ]]; then
  MISSING=()
  for rel in "${NATIVE_EXPECTED[@]}"; do
    [[ -s "${PROJECT_ROOT}/${rel}" ]] || MISSING+=("${rel}")
  done
  if [[ -z "${MOTION_INSTALL_SRC}" || ! -x "${MOTION_INSTALL_SRC}/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node" || ! -s "${MOTION_INSTALL_SRC}/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node" ]]; then
    MISSING+=("runtime/motion/install/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node")
  fi
  if [[ -n "${MOTION_INSTALL_SRC}" && -e "${MOTION_INSTALL_SRC}/humanoid_motion_server/lib/humanoid_motion_server/hc_pinocchio_sim_node" && ! -s "${MOTION_INSTALL_SRC}/humanoid_motion_server/lib/humanoid_motion_server/hc_pinocchio_sim_node" ]]; then
    MISSING+=("runtime/motion/install/humanoid_motion_server/lib/humanoid_motion_server/hc_pinocchio_sim_node (0-byte empty file; rebuild motion workspace)")
  fi
  if [[ ${#MISSING[@]} -gt 0 ]]; then
    echo "ERROR: missing or empty required compiled artifacts before packaging:" >&2
    printf '  - %s\n' "${MISSING[@]}" >&2
    echo "Run with --build-native --build-motion (or build them first)." >&2
    exit 1
  fi
  if [[ ! -e "${PROJECT_ROOT}/.git" ]]; then
    echo "ERROR: a production package requires a Git checkout with both motion submodules" >&2
    exit 1
  fi
  /usr/bin/python3 "${PROJECT_ROOT}/tools/runtime/verify_checkout.py" --motion-install "${MOTION_INSTALL_SRC}"
fi

INCLUDE_DEPS=0
if [[ "${WITH_DEPS}" == "yes" ]]; then
  if [[ ! -d "${PROJECT_ROOT}/.deps" ]]; then
    echo "ERROR: --with-deps requested but ${PROJECT_ROOT}/.deps does not exist." >&2
    exit 1
  fi
  INCLUDE_DEPS=1
elif [[ "${WITH_DEPS}" == "auto" && -d "${PROJECT_ROOT}/.deps" ]]; then
  INCLUDE_DEPS=1
fi

STAGE_DIR="$(mktemp -d "${TMPDIR:-/tmp}/hc-teleop-deb-stage.XXXXXX")"
trap 'rm -rf "${STAGE_DIR}"' EXIT

APP_DST="${STAGE_DIR}${PREFIX}"
mkdir -p \
  "${STAGE_DIR}/DEBIAN" \
  "${APP_DST}" \
  "${STAGE_DIR}/usr/bin" \
  "${STAGE_DIR}/lib/systemd/system" \
  "${STAGE_DIR}/var/lib/hc-teleop-robotic"

echo "[build_deb] Staging ${PKG_NAME} ${VERSION} (${ARCH}) -> ${PREFIX} (with_deps=${INCLUDE_DEPS})"

# Copy top-level entrypoints and docs
for top_file in \
  run.sh \
  run_generic_controller.sh \
  requirements.txt \
  requirements-camera.txt \
  requirements-sim.txt \
  README.md \
  TELEOP.md; do
  if [[ -f "${PROJECT_ROOT}/${top_file}" ]]; then
    cp -a "${PROJECT_ROOT}/${top_file}" "${APP_DST}/${top_file}"
  fi
done
chmod 0755 "${APP_DST}/run.sh" "${APP_DST}/run_generic_controller.sh"

# Copy runtime Python/shell trees cleanly (excluding caches, build dirs, and untracked robot profiles)
copy_tree() {
  local src_rel="$1"
  local dst_dir="${APP_DST}/${src_rel}"
  mkdir -p "$(dirname -- "${dst_dir}")"
  tar -C "${PROJECT_ROOT}" \
    --exclude='__pycache__' \
    --exclude='*.pyc' \
    --exclude='*.pyo' \
    --exclude='.pytest_cache' \
    --exclude='*.o' \
    --exclude='*.a' \
    --exclude='CMakeFiles' \
    --exclude='adapters/v23/cpp/build' \
    --exclude='adapters/core/cpp/build' \
    --exclude='adapters/robots' \
    --exclude='tools/ci' \
    --exclude='upload_client/tests' \
    -cf - "${src_rel}" | tar -C "${APP_DST}" -xf -
}

for tree in middleware interfaces simulation upload_client tools; do
  [[ -d "${PROJECT_ROOT}/${tree}" ]] && copy_tree "${tree}"
done
copy_tree "adapters"
# Compile pure-C _crc64 accelerator automatically if gcc is present so read-only /opt
# installs never degrade 100-300x to pure-Python byte-by-byte CRC64.
if [[ ! -s "${APP_DST}/upload_client/humanoid_upload/_crc64_${HOST_ARCH}.so" \
   && -f "${APP_DST}/upload_client/humanoid_upload/_crc64.c" ]] \
   && command -v gcc >/dev/null 2>&1; then
  gcc -O3 -shared -fPIC \
    "${APP_DST}/upload_client/humanoid_upload/_crc64.c" \
    -o "${APP_DST}/upload_client/humanoid_upload/_crc64_${HOST_ARCH}.so" || { rm -f "${APP_DST}/upload_client/humanoid_upload/_crc64_${HOST_ARCH}.so"; }
fi
if [[ "${ALLOW_MISSING_NATIVE}" -eq 0 && ! -s "${APP_DST}/upload_client/humanoid_upload/_crc64_${HOST_ARCH}.so" ]]; then
  echo "Missing staged CRC64 native accelerator" >&2
  exit 1
fi

# Copy ONLY tracked built-in robot profiles (never ephemeral user imports)
mkdir -p "${APP_DST}/adapters/robots"
for prof in x1 x1l openarmx HC_REALMAN; do
  if [[ -d "${PROJECT_ROOT}/adapters/robots/${prof}" ]]; then
    tar -C "${PROJECT_ROOT}/adapters/robots" \
      --exclude='__pycache__' \
      --exclude='*.pyc' \
      --exclude='*.zip' \
      -cf - "${prof}" | tar -C "${APP_DST}/adapters/robots" -xf -
  fi
done

# Copy compiled v23 C++ solver executable (without intermediate CMake build files)
if [[ -x "${PROJECT_ROOT}/adapters/v23/cpp/build/controller_v2_3_ros2_cpp" ]]; then
  mkdir -p "${APP_DST}/adapters/v23/cpp/build"
  install -m 0755 \
    "${PROJECT_ROOT}/adapters/v23/cpp/build/controller_v2_3_ros2_cpp" \
    "${APP_DST}/adapters/v23/cpp/build/controller_v2_3_ros2_cpp"
fi

# Relocate compiled colcon motion overlay into <prefix>/install_motion
# Dereference (-h) so colcon --symlink-install links become real packaged files.
if [[ -n "${MOTION_INSTALL_SRC}" && -d "${MOTION_INSTALL_SRC}" ]]; then
  MOTION_INSTALL_REAL="$(cd -- "${MOTION_INSTALL_SRC}" && pwd -P)"
  mkdir -p "${APP_DST}/install_motion"
  tar -h -C "${MOTION_INSTALL_SRC}" \
    --exclude='__pycache__' \
    --exclude='*.pyc' \
    -cf - . | tar -C "${APP_DST}/install_motion" -xf -

  # Relocate any absolute build-host prefix paths inside colcon setup/package/ament_index files
  /usr/bin/python3 - "${APP_DST}/install_motion" "${MOTION_INSTALL_REAL}" "${PREFIX}/install_motion" <<'PY'
from pathlib import Path
import sys

root = Path(sys.argv[1])
old_prefix = sys.argv[2]
new_prefix = sys.argv[3]
text_exts = {".sh", ".bash", ".zsh", ".ps1", ".dsv", ".cmake", ".pc", ".txt", ".py", ".xml", ".json", ".yaml", ".yml"}
for path in root.rglob("*"):
    if not path.is_file() or path.is_symlink():
        continue
    if path.suffix not in text_exts and "ament_index" not in path.parts:
        continue
    try:
        blob = path.read_bytes()
    except OSError:
        continue
    if b"\x00" in blob:
        continue
    try:
        raw = blob.decode("utf-8")
    except UnicodeDecodeError:
        continue
    if old_prefix in raw:
        path.write_text(raw.replace(old_prefix, new_prefix), encoding="utf-8")
PY

  # Strip debug info from staged ELF binaries to keep package compact and fast to load
  if command -v strip >/dev/null 2>&1; then
    for bin_rel in \
      "adapters/v23/cpp/build/controller_v2_3_ros2_cpp" \
      "install_motion/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node" \
      "install_motion/humanoid_motion_server/lib/humanoid_motion_server/hc_pinocchio_sim_node"; do
      if [[ -f "${APP_DST}/${bin_rel}" && -s "${APP_DST}/${bin_rel}" ]]; then
        strip --strip-debug "${APP_DST}/${bin_rel}" 2>/dev/null || true
      fi
    done
  fi

  # Normalize RUNPATH on motion executables and Python interface libraries if patchelf is available
  if command -v patchelf >/dev/null 2>&1; then
    for bin_rel in \
      "install_motion/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node" \
      "install_motion/humanoid_motion_server/lib/humanoid_motion_server/hc_pinocchio_sim_node"; do
      if [[ -f "${APP_DST}/${bin_rel}" && -s "${APP_DST}/${bin_rel}" ]]; then
        patchelf --set-rpath '$ORIGIN/../../../humanoid_motion_interfaces/lib:/opt/ros/humble/lib:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/lib/x86_64-linux-gnu' \
          "${APP_DST}/${bin_rel}" 2>/dev/null || true
      fi
    done
    while IFS= read -r so_file; do
      [[ -f "${so_file}" ]] || continue
      patchelf --set-rpath '$ORIGIN:$ORIGIN/../../../../lib:/opt/ros/humble/lib:/opt/ros/humble/lib/aarch64-linux-gnu:/opt/ros/humble/lib/x86_64-linux-gnu' \
        "${so_file}" 2>/dev/null || true
    done < <(find "${APP_DST}/install_motion/humanoid_motion_interfaces" -type f -name '*.so*' 2>/dev/null || true)
  fi
fi

# Verify no external/dangling symlinks leaked into the staged application tree
/usr/bin/python3 - "${APP_DST}" <<'PY'
from pathlib import Path
import sys

app_dst = Path(sys.argv[1]).resolve()
bad = []
for p in app_dst.rglob("*"):
    if p.is_symlink():
        try:
            target = p.resolve(strict=True)
            if not target.is_relative_to(app_dst):
                bad.append(f"{p.relative_to(app_dst)} -> {target}")
        except OSError:
            bad.append(f"{p.relative_to(app_dst)} -> DANGLING")
if bad:
    print("ERROR: staged package contains external or dangling symlinks:", file=sys.stderr)
    for item in bad[:20]:
        print(f"  - {item}", file=sys.stderr)
    raise SystemExit(1)
PY

# Optionally bundle .deps for offline self-contained target installation
if [[ "${INCLUDE_DEPS}" -eq 1 ]]; then
  mkdir -p "${APP_DST}/.deps"
  tar -C "${PROJECT_ROOT}/.deps" \
    --exclude='__pycache__' \
    --exclude='*.pyc' \
    -cf - . | tar -C "${APP_DST}/.deps" -xf -
fi

# Precompile Python bytecode with final install prefix so read-only /opt installs
# never recompile .py files from scratch at runtime across concurrent worker spawns.
echo "[build_deb] Precompiling Python 3 bytecode for read-only install..."
/usr/bin/python3 -m compileall -qq -j 0 -s "${APP_DST}" -p "${PREFIX}" "${APP_DST}" || true

# Emit immutable PACKAGE_MANIFEST.json for tools/runtime/verify_checkout.py
/usr/bin/python3 - "${APP_DST}" "${PKG_NAME}" "${VERSION}" "${ARCH}" "${PREFIX}" "${MAIN_COMMIT}" "${MOTION_SERVER_COMMIT}" "${MOTION_IFACE_COMMIT}" "${INCLUDE_DEPS}" "${ALLOW_MISSING_NATIVE}" "${EXT_SUFFIX}" "${HOST_ARCH}" <<'PY'
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import sys

app_dst = Path(sys.argv[1])
pkg_name, version, arch, prefix = sys.argv[2:6]
main_commit, motion_commit, iface_commit = sys.argv[6:9]
include_deps = sys.argv[9] == "1"
allow_missing = sys.argv[10] == "1"
ext_suffix = sys.argv[11]
host_arch = sys.argv[12]

candidates = [
    "adapters/v23/cpp/build/controller_v2_3_ros2_cpp",
    f"adapters/v23/src/_v23_ik_cpp{ext_suffix}",
    f"adapters/core/_arm_teleop_math_cpp{ext_suffix}",
    f"adapters/core/_collision_guard_cpp{ext_suffix}",
    f"middleware/core/media/_rtp_fec_cpp{ext_suffix}",
    f"middleware/core/recording/_recording_cdr_cpp{ext_suffix}",
    "middleware/core/recording/_depth_png16.so",
    f"upload_client/humanoid_upload/_crc64_{host_arch}.so",
    "install_motion/humanoid_motion_server/lib/humanoid_motion_server/humanoid_motion_control_node",
    "install_motion/humanoid_motion_server/lib/humanoid_motion_server/hc_pinocchio_sim_node",
]
required_artifacts = []
artifact_sha256 = {}
for rel in candidates:
    fp = app_dst / rel
    if fp.is_file():
        required_artifacts.append(rel)
        h = hashlib.sha256()
        with fp.open("rb") as f:
            for chunk in iter(lambda: f.read(1 << 20), b""):
                h.update(chunk)
        artifact_sha256[rel] = h.hexdigest()

manifest = {
    "schema_version": "hc-teleop-package-manifest/v1",
    "package": pkg_name,
    "package_version": version,
    "arch": arch,
    "prefix": prefix,
    "main_commit": main_commit,
    "motion_server_commit": motion_commit,
    "motion_interfaces_commit": iface_commit,
    "with_deps": include_deps,
    "allow_missing_native": allow_missing,
    "built_at_utc": datetime.now(timezone.utc).isoformat(),
    "required_artifacts": required_artifacts,
    "artifact_sha256": artifact_sha256,
}
(app_dst / "PACKAGE_MANIFEST.json").write_text(
    json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
    encoding="utf-8",
)
PY

# Keep the factory unit under dpkg control. User-editable unit sources are
# reviewed separately. Never give PID 1 a path inside a writable home.
printf '{"user":"%s","home":"%s"}\n' "${SERVICE_USER}" "${SERVICE_HOME}" > "${APP_DST}/tools/packaging/service.json"
ln -s "${PREFIX}/tools/packaging/site_config.py" "${STAGE_DIR}/usr/bin/hc-teleop-units"
chmod 0755 "${APP_DST}/tools/packaging/site_config.py"
ln -s "${PREFIX}/run.sh" "${STAGE_DIR}/usr/bin/hc-teleop"

sed \
  -e "s|@PREFIX@|${PREFIX}|g" \
  -e "s|@SERVICE_USER@|${SERVICE_USER}|g" \
  "${SCRIPT_DIR}/systemd/hc-teleop.service" \
  > "${STAGE_DIR}/lib/systemd/system/hc-teleop.service"
chmod 0644 "${STAGE_DIR}/lib/systemd/system/hc-teleop.service"

# Package the fully rendered unit as the review baseline, even in offline images.
cp "${STAGE_DIR}/lib/systemd/system/hc-teleop.service" "${APP_DST}/tools/packaging/systemd/hc-teleop.service"

# Ensure executable bits on runtime shell scripts & helpers
chmod 0755 \
  "${APP_DST}/middleware/start.sh" \
  "${APP_DST}/adapters/start.sh" \
  "${APP_DST}/tools/runtime/systemd/install_slices.sh" \
  "${APP_DST}/tools/runtime/systemd/hc-move-to-slice" 2>/dev/null || true

# cp -a and tar preserve private checkout modes even with umask 022.
# dpkg owns the application as root. The unprivileged service and postinst
# must be able to read it. Never change the checkout or site configuration.
chmod -R u=rwX,go=rX "${APP_DST}"

INSTALLED_SIZE_KB="$(du -sk "${STAGE_DIR}" | awk '{print $1}')"

cat > "${STAGE_DIR}/DEBIAN/control" <<EOF
Package: ${PKG_NAME}
Version: ${VERSION}
Section: robotics
Priority: optional
Architecture: ${ARCH}
Maintainer: HCEmbodiedIntelligence <engineering@hc-embodied.local>
Installed-Size: ${INSTALLED_SIZE_KB}
Depends: bash, python3 (>= 3.10), systemd
Recommends: ros-humble-ros-base, ros-humble-pinocchio, ros-humble-hpp-fcl
Description: HC Teleop universal dual-arm/humanoid VR teleoperation, WebRTC & MCAP stack
 Packaged read-only runtime distribution of HC-teleop-robotic (middleware,
 isolated control core, C++17 Pinocchio IK solver, WebRTC media pipeline,
 MCAP/MP4 recorder, and systemd slice/service integration).
EOF

install -m 0755 "${SCRIPT_DIR}/debian/"{preinst,postrm} "${STAGE_DIR}/DEBIAN/"

cat > "${STAGE_DIR}/DEBIAN/postinst" <<EOF
#!/usr/bin/env bash
set -euo pipefail

if [[ "\${1:-}" == "configure" ]]; then
  RUNTIME_DIR="/var/lib/hc-teleop-robotic"
  /usr/bin/python3 -I -B "${PREFIX}/tools/packaging/site_config.py" configure
  dpkg-maintscript-helper rm_conffile /etc/default/hc-teleop -- "\$@"

  if [[ -x "${PREFIX}/tools/runtime/systemd/install_slices.sh" ]] && [[ -d /run/systemd/system ]]; then
    # Install hc-*.slice + hc-teleop.service RT limits drop-in without fencing active user sessions automatically.
    SLICE_OK=0
    if id -u "${SERVICE_USER}" >/dev/null 2>&1; then
      "${PREFIX}/tools/runtime/systemd/install_slices.sh" \
        --apply --preserve-site-units --allow-degraded --allow-user "${SERVICE_USER}" --service-unit hc-teleop.service && SLICE_OK=1 || true
    else
      "${PREFIX}/tools/runtime/systemd/install_slices.sh" \
        --apply --preserve-site-units --allow-degraded --no-allow-user --service-unit hc-teleop.service && SLICE_OK=1 || true
    fi
    # Stop superseded user-space polling fence if present so it does not evict /opt/hc-teleop-robotic workers from hc-*.slice.
    if [[ "\${SLICE_OK}" -eq 1 ]] && systemctl is-active --quiet hc-rt-cpu-fence.service 2>/dev/null; then
      systemctl disable --now hc-rt-cpu-fence.service >/dev/null 2>&1 || true
      echo "[hc-teleop-robotic] Stopped superseded hc-rt-cpu-fence.service (replaced by kernel hc-*.slice cgroups)."
    fi
    systemctl daemon-reload >/dev/null 2>&1 || true
  fi

  echo "[hc-teleop-robotic] Installed to ${PREFIX} (runtime state: \${RUNTIME_DIR})."
  echo "[hc-teleop-robotic] Review ${SERVICE_USER} home HC-teleop-config/hc-teleop (ROS_DOMAIN_ID, HC_AUTH_ENABLED/HC_AUTH_TOKEN, HC_ROBOT_NAME)."
  echo "[hc-teleop-robotic] Review pending systemd changes with sudo hc-teleop-units review."
  echo "[hc-teleop-robotic] When the site is ready, start with sudo systemctl enable --now hc-teleop.service."
fi
EOF
chmod 0755 "${STAGE_DIR}/DEBIAN/postinst"

cat > "${STAGE_DIR}/DEBIAN/prerm" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

if [[ "${1:-}" == "remove" || "${1:-}" == "deconfigure" ]]; then
  if command -v systemctl >/dev/null 2>&1; then
    if [[ -d /run/systemd/system ]]; then
      systemctl stop hc-teleop.service >/dev/null 2>&1 || true
    fi
    systemctl --root=/ disable hc-teleop.service >/dev/null 2>&1 || true
  fi
  if [[ -x /usr/bin/hc-teleop-units ]]; then
    /usr/bin/hc-teleop-units remove-managed
  fi
fi
EOF
chmod 0755 "${STAGE_DIR}/DEBIAN/prerm"

mkdir -p "${OUTPUT_DIR}"
DEB_PATH="${OUTPUT_DIR}/${PKG_NAME}_${VERSION}_${ARCH}.deb"
rm -f "${DEB_PATH}"

Z_FLAGS=(-Zgzip -z6)
if [[ "${COMPRESSION}" == "zstd" ]]; then
  Z_FLAGS=(-Zzstd -z3)
elif [[ "${COMPRESSION}" == "gzip" ]]; then
  Z_FLAGS=(-Zgzip -z6)
elif [[ "${COMPRESSION}" == "auto" ]]; then
  if dpkg-deb --help 2>&1 | grep -q 'zstd'; then
    Z_FLAGS=(-Zzstd -z3)
  fi
else
  echo "ERROR: invalid --compression value: ${COMPRESSION}" >&2
  exit 2
fi

if dpkg-deb --help 2>&1 | grep -q -- '--root-owner-group'; then
  dpkg-deb --root-owner-group "${Z_FLAGS[@]}" --build "${STAGE_DIR}" "${DEB_PATH}"
elif command -v fakeroot >/dev/null 2>&1; then
  fakeroot dpkg-deb "${Z_FLAGS[@]}" --build "${STAGE_DIR}" "${DEB_PATH}"
else
  dpkg-deb "${Z_FLAGS[@]}" --build "${STAGE_DIR}" "${DEB_PATH}"
fi

echo "[build_deb] Built package: ${DEB_PATH}"
ls -lh "${DEB_PATH}"
