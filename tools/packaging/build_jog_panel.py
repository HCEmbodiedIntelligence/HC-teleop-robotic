#!/usr/bin/env python3
"""Cross-platform packager for HC Jog Panel (Linux x86_64/aarch64 AppImage & Windows x64 exe)."""
from __future__ import annotations

import argparse
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys
import urllib.request

REPO_ROOT = Path(__file__).resolve().parents[2]
RUNTIME_BASE_URL = "https://github.com/AppImage/type2-runtime/releases/download/continuous"

ASSET_FILES: tuple[tuple[str, str], ...] = (
    ("adapters/robots/x1/arm_teleop.yaml", "adapters/robots/x1"),
    ("adapters/robots/x1/urdf/hc_tj_robot.urdf", "adapters/robots/x1/urdf"),
    ("adapters/robots/x1l/arm_teleop.yaml", "adapters/robots/x1l"),
    ("adapters/robots/x1l/urdf/x1l.urdf", "adapters/robots/x1l/urdf"),
)

HIDDEN_IMPORTS: tuple[str, ...] = (
    "aiohttp",
    "yaml",
    "psutil",
    "PyQt5.sip",
    "PyQt5.QtCore",
    "PyQt5.QtGui",
    "PyQt5.QtWidgets",
)

EXCLUDED_MODULES: tuple[str, ...] = (
    "rclpy",
    "sensor_msgs",
    "std_msgs",
    "geometry_msgs",
    "builtin_interfaces",
    "rosidl_runtime_py",
    "numpy",
    "scipy",
    "torch",
    "torchvision",
    "cv2",
    "matplotlib",
    "pybullet",
    "pinocchio",
    "av",
    "aiortc",
    "PIL",
    "pytest",
    "tkinter",
    "IPython",
    "jupyter",
    "PyQt5.QtWebEngineWidgets",
    "PyQt5.QtWebEngineCore",
    "PyQt5.QtQml",
    "PyQt5.QtQuick",
    "PyQt5.QtMultimedia",
    "PyQt5.QtBluetooth",
    "PyQt5.QtNfc",
    "PyQt5.QtPositioning",
    "PyQt5.QtSensors",
    "PyQt5.QtSerialPort",
    "PyQt5.QtSql",
    "PyQt5.QtTest",
    "PyQt5.QtXml",
    "PyQt5.QtDesigner",
    "PyQt5.QtHelp",
)

SVG_ICON = """<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 128 128">
  <rect width="128" height="128" rx="24" fill="#111827"/>
  <rect x="12" y="12" width="104" height="104" rx="18" fill="none" stroke="#10B981" stroke-width="6"/>
  <text x="64" y="76" font-family="sans-serif" font-size="44" font-weight="bold"
        text-anchor="middle" fill="#F9FAFB">HC</text>
</svg>
"""


def normalize_linux_arch(machine: str | None = None) -> str:
    raw = (machine or platform.machine()).strip().lower()
    if raw in ("x86_64", "amd64"):
        return "x86_64"
    if raw in ("aarch64", "arm64"):
        return "aarch64"
    return raw


def _run_pyinstaller(work_dir: Path, *, onefile: bool, app_name: str) -> Path:
    dist_dir = work_dir / "pyinstaller_dist"
    build_dir = work_dir / "pyinstaller_build"
    spec_dir = work_dir / "pyinstaller_spec"
    for folder in (dist_dir, build_dir, spec_dir):
        if folder.exists():
            shutil.rmtree(folder)
        folder.mkdir(parents=True, exist_ok=True)

    cmd = [
        sys.executable,
        "-m",
        "PyInstaller",
        "--noconfirm",
        "--clean",
        "--windowed",
        "--onefile" if onefile else "--onedir",
        "--name",
        app_name,
        "--paths",
        str(REPO_ROOT),
        "--distpath",
        str(dist_dir),
        "--workpath",
        str(build_dir),
        "--specpath",
        str(spec_dir),
    ]
    for src_rel, dst_rel in ASSET_FILES:
        src_path = REPO_ROOT / src_rel
        if not src_path.is_file():
            raise FileNotFoundError(f"Missing required asset file: {src_path}")
        cmd.extend(["--add-data", f"{src_path}{os.pathsep}{dst_rel}"])
    for mod in HIDDEN_IMPORTS:
        cmd.extend(["--hidden-import", mod])
    for mod in EXCLUDED_MODULES:
        cmd.extend(["--exclude-module", mod])
    cmd.append(str(REPO_ROOT / "tools" / "waist_jog_panel.py"))

    subprocess.run(cmd, cwd=str(REPO_ROOT), check=True)
    if onefile:
        exe_suffix = ".exe" if sys.platform == "win32" else ""
        return dist_dir / f"{app_name}{exe_suffix}"
    return dist_dir / app_name


def _ensure_appimage_runtime(arch: str, work_dir: Path, runtime_path: Path | None) -> Path:
    if runtime_path is not None:
        if not runtime_path.is_file():
            raise FileNotFoundError(f"AppImage runtime not found: {runtime_path}")
        return runtime_path
    cached = work_dir / f"runtime-{arch}"
    if cached.is_file() and cached.stat().st_size > 32_768:
        return cached
    cached.parent.mkdir(parents=True, exist_ok=True)
    url = f"{RUNTIME_BASE_URL}/runtime-{arch}"
    print(f"Downloading AppImage type2 runtime: {url}")
    tmp_path = cached.with_suffix(".tmp")
    urllib.request.urlretrieve(url, tmp_path)
    tmp_path.replace(cached)
    return cached


def _package_linux_appimage(
    onedir: Path,
    output_dir: Path,
    work_dir: Path,
    arch: str,
    runtime_path: Path | None,
) -> Path:
    mksquashfs = shutil.which("mksquashfs")
    if not mksquashfs:
        raise RuntimeError("mksquashfs is required on Linux (install squashfs-tools)")

    appdir = work_dir / "AppDir"
    if appdir.exists():
        shutil.rmtree(appdir)
    usr_bin = appdir / "usr" / "bin"
    usr_bin.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(onedir, usr_bin, symlinks=True)

    apprun = appdir / "AppRun"
    apprun.write_text(
        "#!/bin/bash\n"
        'HERE="$(dirname "$(readlink -f "${0}")")"\n'
        'exec "${HERE}/usr/bin/hc-jog-panel" --transport ws "$@"\n',
        encoding="utf-8",
    )
    apprun.chmod(0o755)

    (appdir / "hc-jog-panel.desktop").write_text(
        "[Desktop Entry]\n"
        "Type=Application\n"
        "Name=HC Jog Panel\n"
        "Exec=hc-jog-panel\n"
        "Icon=hc-jog-panel\n"
        "Categories=Utility;Robotics;\n"
        "Terminal=false\n",
        encoding="utf-8",
    )
    (appdir / "hc-jog-panel.svg").write_text(SVG_ICON, encoding="utf-8")
    (appdir / ".DirIcon").symlink_to("hc-jog-panel.svg")

    squashfs_path = work_dir / "payload.squashfs"
    if squashfs_path.exists():
        squashfs_path.unlink()
    subprocess.run(
        [
            mksquashfs,
            str(appdir),
            str(squashfs_path),
            "-root-owned",
            "-noappend",
            "-comp",
            "gzip",
            "-b",
            "131072",
        ],
        check=True,
    )

    runtime = _ensure_appimage_runtime(arch, work_dir, runtime_path)
    output_dir.mkdir(parents=True, exist_ok=True)
    target = output_dir / f"HC-JogPanel-{arch}.AppImage"
    tmp_out = target.with_suffix(".tmp")
    with open(tmp_out, "wb") as dst:
        with open(runtime, "rb") as rt:
            shutil.copyfileobj(rt, dst)
        with open(squashfs_path, "rb") as sq:
            shutil.copyfileobj(sq, dst)
    tmp_out.chmod(0o755)
    tmp_out.replace(target)
    return target


def build(
    *,
    output_dir: Path,
    work_dir: Path,
    runtime_path: Path | None = None,
    skip_appimage: bool = False,
) -> Path:
    output_dir = output_dir.resolve()
    work_dir = work_dir.resolve()
    if sys.platform == "win32":
        built = _run_pyinstaller(work_dir, onefile=True, app_name="HC-JogPanel-win64")
        output_dir.mkdir(parents=True, exist_ok=True)
        target = output_dir / "HC-JogPanel-win64.exe"
        shutil.copy2(built, target)
        return target

    if not sys.platform.startswith("linux"):
        raise RuntimeError(f"Unsupported packaging platform: {sys.platform}")

    arch = normalize_linux_arch()
    onedir = _run_pyinstaller(work_dir, onefile=False, app_name="hc-jog-panel")
    if skip_appimage:
        output_dir.mkdir(parents=True, exist_ok=True)
        target_dir = output_dir / f"HC-JogPanel-{arch}"
        if target_dir.exists():
            shutil.rmtree(target_dir)
        shutil.copytree(onedir, target_dir, symlinks=True)
        return target_dir
    return _package_linux_appimage(onedir, output_dir, work_dir, arch, runtime_path)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Package HC Jog Panel for Linux AppImage / Windows exe")
    parser.add_argument("--output-dir", type=Path, default=REPO_ROOT / "dist")
    parser.add_argument("--work-dir", type=Path, default=REPO_ROOT / "build_jog_panel")
    parser.add_argument("--runtime-path", type=Path, default=None)
    parser.add_argument("--skip-appimage", action="store_true")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    out = build(
        output_dir=args.output_dir,
        work_dir=args.work_dir,
        runtime_path=args.runtime_path,
        skip_appimage=args.skip_appimage,
    )
    size_mb = out.stat().st_size / (1024 * 1024) if out.is_file() else 0.0
    print(f"Built package: {out} ({size_mb:.1f} MB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
