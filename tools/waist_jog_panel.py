#!/usr/bin/env python3
"""X1 / X1L 全身点动面板。只有收到有效控制权、硬件就绪与对应反馈后才允许点动。"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
import threading
import time

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from tools.jog.profiles import (
    WaistJointSpec,
    WaistPreset,
    RobotWaistProfile,
    FingerJointSpec,
    clamp,
    ensure_robot_profile,
    format_waist_angles_deg,
    resolve_profile_id_from_status,
    resolve_target,
    PROJECT_ROOT,
    ARM_JOINT_ORDER,
    RIGHT_ARM_JOINTS,
    LEFT_ARM_JOINTS,
    ARM_JOINT_LABELS,
    ROBOT_WAIST_PROFILES,
)
from tools.jog.feedback import (
    RobotClockAnchor,
    JointFeedback,
)
from tools.jog.body import (
    WaistJogEngine,
)
from tools.jog.hands import (
    HandJogEngine,
)
from tools.jog.chassis import (
    ArmDragStateTracker,
    ChassisJogEngine,
)
from tools.jog.client import (
    MiddlewareHttpClient,
)
from tools.jog.discovery import (
    detect_route_interface,
    detect_local_ip_for_peer,
    build_fastdds_unicast_xml,
    configure_fastdds_environment,
    parse_pico_discovery_reply,
    DiscoveredRobot,
    deduplicate_discovered_robots,
    enumerate_broadcast_targets,
    probe_robot_endpoint,
    discover_robots,
    PICO_DISCOVERY_PROBE,
    PANEL_DISCOVERY_PROBE,
    DEFAULT_DISCOVERY_PORT,
)

__all__ = [
    "ARM_JOINT_LABELS",
    "ARM_JOINT_ORDER",
    "ArmDragStateTracker",
    "ChassisJogEngine",
    "DEFAULT_DISCOVERY_PORT",
    "DiscoveredRobot",
    "FingerJointSpec",
    "HandJogEngine",
    "JointFeedback",
    "LEFT_ARM_JOINTS",
    "MiddlewareHttpClient",
    "PANEL_DISCOVERY_PROBE",
    "PICO_DISCOVERY_PROBE",
    "PROJECT_ROOT",
    "RIGHT_ARM_JOINTS",
    "ROBOT_WAIST_PROFILES",
    "RobotClockAnchor",
    "RobotWaistProfile",
    "WaistJogEngine",
    "WaistJointSpec",
    "WaistPreset",
    "build_fastdds_unicast_xml",
    "clamp",
    "configure_fastdds_environment",
    "deduplicate_discovered_robots",
    "detect_local_ip_for_peer",
    "detect_route_interface",
    "discover_robots",
    "ensure_robot_profile",
    "enumerate_broadcast_targets",
    "format_waist_angles_deg",
    "main",
    "parse_args",
    "parse_pico_discovery_reply",
    "probe_robot_endpoint",
    "resolve_profile_id_from_status",
    "resolve_target",
    "run_gui",
]


def _select_ws_transport(
    args: argparse.Namespace,
    selected_discovery: DiscoveredRobot | None,
    http_client: MiddlewareHttpClient,
) -> tuple[bool, bool]:
    """Decide (use_ws, remote_ws_supported) cleanly across frozen, ROS, and dev builds."""
    import importlib.util

    frozen = bool(getattr(sys, "frozen", False))
    has_rclpy = (not frozen) and (importlib.util.find_spec("rclpy") is not None)
    remote_ws_ok = bool(getattr(selected_discovery, "jog_ws_control", False))
    if selected_discovery is None:
        try:
            snap = http_client._request("GET", "/api/status", timeout=0.8)
            if isinstance(snap, dict):
                remote_ws_ok = bool(snap.get("jog_ws_control", False))
        except Exception:
            remote_ws_ok = False

    mode = str(getattr(args, "transport", "auto") or "auto").strip().lower()
    if mode == "ws" or frozen or not has_rclpy:
        return True, remote_ws_ok
    if mode == "dds":
        return False, remote_ws_ok
    return remote_ws_ok, remote_ws_ok


def run_gui(args: argparse.Namespace) -> int:
    from PyQt5 import QtWidgets
    from tools.jog.dialog import _select_robot_via_discovery_dialog
    from tools.jog.session import JogSession
    from tools.jog.telemetry import ws_telemetry_worker
    from tools.jog.window import WaistJogWindow

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)

    while True:
        selected_discovery: DiscoveredRobot | None = None
        explicit_ip = str(args.robot_ip or "").strip()
        explicit_robot = str(args.robot or "").strip().lower()
        if explicit_robot == "auto":
            explicit_robot = ""

        from_dialog = False
        try:
            if not explicit_ip and not args.no_discover:
                selected_discovery = _select_robot_via_discovery_dialog(app, args)
                if selected_discovery is None:
                    return 0
                robot_ip = selected_discovery.robot_ip
                from_dialog = True
            else:
                if not explicit_ip:
                    explicit_robot = explicit_robot or "x1l"
                    explicit_ip = ensure_robot_profile(explicit_robot).default_ip
                robot_ip = explicit_ip
                selected_discovery = probe_robot_endpoint(robot_ip, http_port=args.http_port, timeout=1.0)
            http_client = MiddlewareHttpClient(robot_ip, args.http_port)
            domain = args.domain_id
            if selected_discovery is None and domain is None:
                domain = http_client.detect_remote_domain_id()
            profile, domain_id = resolve_target(
                "" if from_dialog else explicit_robot,
                None if from_dialog else domain,
                selected_discovery,
            )
        except ValueError as exc:
            QtWidgets.QMessageBox.warning(None, "连接已取消", str(exc))
            return 2

        use_ws, remote_ws_ok = _select_ws_transport(args, selected_discovery, http_client)
        bg_stop = threading.Event()
        spin_thread: threading.Thread | None = None
        fastdds_xml: str | None = None
        rclpy_mod: Any = None

        if use_ws:
            from tools.jog.ws_bridge import WaistJogWsBridge

            session = JogSession(
                args,
                profile,
                robot_ip,
                domain_id,
                http_client,
                selected_discovery.instance_id if selected_discovery else "",
                None,
            )
            ros_node = WaistJogWsBridge(session)
            ros_node.set_remote_ws_control_supported(
                remote_ws_ok or robot_ip in ("127.0.0.1", "localhost")
            )
        else:
            import rclpy as rclpy_mod
            from tools.jog.bridge import WaistJogRosBridge

            fastdds_xml = configure_fastdds_environment(robot_ip, domain_id)
            session = JogSession(
                args,
                profile,
                robot_ip,
                domain_id,
                http_client,
                selected_discovery.instance_id if selected_discovery else "",
                fastdds_xml,
            )
            rclpy_mod.init()
            ros_node = WaistJogRosBridge(session)

            def _spin_worker() -> None:
                while not bg_stop.is_set() and rclpy_mod.ok():
                    rclpy_mod.spin_once(ros_node, timeout_sec=0.01)

            spin_thread = threading.Thread(target=_spin_worker, daemon=True)
            spin_thread.start()

        ws_thread = threading.Thread(
            target=ws_telemetry_worker, args=(session, ros_node, bg_stop), daemon=True
        )
        ws_thread.start()

        switch_target: tuple[str, str, int | None, int] | None = None
        try:
            window = WaistJogWindow(session, ros_node)
            window.show()
            exit_code = app.exec_()
            switch_target = window.pending_switch_target
        finally:
            bg_stop.set()
            deadline = time.monotonic() + 1.0
            join_list = [ws_thread] if spin_thread is None else [spin_thread, ws_thread]
            for thread in join_list:
                thread.join(timeout=max(0.0, deadline - time.monotonic()))
            ros_node.destroy_node()
            if rclpy_mod is not None and rclpy_mod.ok():
                rclpy_mod.shutdown()
            if fastdds_xml and Path(fastdds_xml).name.startswith("hc_waist_jog_fastdds_"):
                Path(fastdds_xml).unlink(missing_ok=True)
                os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)

        if switch_target is None:
            return int(exit_code)

        t_pid, t_ip, t_dom, t_port = switch_target
        if use_ws:
            args.robot = t_pid
            args.robot_ip = t_ip
            args.domain_id = t_dom
            args.http_port = t_port
            args.no_discover = True
            continue

        new_argv = [
            sys.executable,
            str(Path(__file__).resolve()),
            "--robot-ip",
            t_ip,
            "--http-port",
            str(t_port),
            "--transport",
            str(getattr(args, "transport", "auto") or "auto"),
        ]
        if t_pid:
            new_argv.extend(["--robot", t_pid])
        if t_dom is not None:
            new_argv.extend(["--domain-id", str(t_dom)])
        if args.speed_deg_s and args.speed_deg_s > 0:
            new_argv.extend(["--speed-deg-s", str(args.speed_deg_s)])
        os.execv(sys.executable, new_argv)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="HC 全身单关节点动控制上位机（支持头显同款 UDP 5006 广播发现、免 ROS WebSocket 与多机器人切换）"
    )
    parser.add_argument(
        "--robot",
        default="",
        help="目标机型（留空或 auto 则按发现/连接的机器人自动识别 x1l / x1 等）",
    )
    parser.add_argument(
        "--robot-ip",
        default="",
        help="机器人 IP（留空则启动头显同款局域网广播发现窗口，自由选择在线机器人）",
    )
    parser.add_argument(
        "--domain-id",
        type=int,
        default=None,
        help="ROS_DOMAIN_ID（默认自动读取目标机器人中间件配置，x1l=0, x1=13）",
    )
    parser.add_argument(
        "--http-port",
        type=int,
        default=7876,
        help="机器人中间件 Web API 端口（默认 7876）",
    )
    parser.add_argument(
        "--discovery-port",
        type=int,
        default=DEFAULT_DISCOVERY_PORT,
        help="VR 头显同款 UDP 广播发现端口（默认 5006）",
    )
    parser.add_argument(
        "--no-discover",
        action="store_true",
        help="跳过启动发现选择弹窗，直接按 --robot 默认 IP 连接",
    )
    parser.add_argument(
        "--speed-deg-s",
        type=float,
        default=0.0,
        help="初始点动速度 (°/s，默认 8.0 °/s)",
    )
    parser.add_argument(
        "--transport",
        choices=("auto", "ws", "dds"),
        default="auto",
        help="控制传输后端（auto 优先免 ROS WebSocket 并兼容旧版 DDS，ws 强制纯 WebSocket，dds 强制本地 ROS 2）",
    )
    parser.add_argument(
        "--smoke-test",
        action="store_true",
        help="校验打包内置资源与运行依赖后立即退出（供 CI 冒烟测试使用）",
    )
    return parser.parse_args(argv)


def _requested_transport_from_argv() -> str:
    for idx, tok in enumerate(sys.argv[1:]):
        if tok == "--transport" and idx + 2 < len(sys.argv):
            return str(sys.argv[idx + 2]).strip().lower()
        if tok.startswith("--transport="):
            return tok.split("=", 1)[1].strip().lower()
    return "auto"


def _ensure_system_ros_python() -> None:
    """开发机缺少 GUI 依赖或显式要求 DDS 时，自动切换到带 PyQt5 + ROS 2 的系统 Python。"""
    if getattr(sys, "frozen", False) or not sys.platform.startswith("linux"):
        return
    if os.environ.get("_HC_WAIST_JOG_BOOTSTRAPPED") == "1":
        return
    req_transport = _requested_transport_from_argv()
    if req_transport == "ws":
        return

    import importlib.util

    missing_ui_deps = any(
        importlib.util.find_spec(mod) is None for mod in ("PyQt5", "aiohttp", "yaml")
    )
    sys_py = Path("/usr/bin/python3")
    ros_setup = Path("/opt/ros/humble/setup.bash")
    need_sys_py = missing_ui_deps and sys_py.is_file() and Path(sys.executable).resolve() != sys_py.resolve()
    need_ros = (
        (req_transport == "dds" or missing_ui_deps)
        and ros_setup.is_file()
        and "AMENT_PREFIX_PATH" not in os.environ
    )
    if need_sys_py or need_ros:
        import shlex

        py_bin = str(sys_py) if (need_sys_py or sys_py.is_file()) else shlex.quote(sys.executable)
        script = shlex.quote(str(Path(__file__).resolve()))
        forwarded = " ".join(shlex.quote(a) for a in sys.argv[1:])
        bash_cmd = (
            "export _HC_WAIST_JOG_BOOTSTRAPPED=1; "
            "if [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi; "
            f"exec {py_bin} {script} {forwarded}"
        )
        os.execv("/bin/bash", ["/bin/bash", "-c", bash_cmd])


def _ensure_std_streams() -> None:
    """Guarantee writable stdout/stderr when launched with PyInstaller --windowed."""
    if sys.stdout is None:
        sys.stdout = open(os.devnull, "w", encoding="utf-8")
    if sys.stderr is None:
        sys.stderr = open(os.devnull, "w", encoding="utf-8")


def _run_smoke_test() -> int:
    """Verify bundled runtime dependencies, WebSocket bridge, and URDF/YAML assets."""
    import aiohttp  # noqa: F401
    import psutil  # noqa: F401
    import yaml  # noqa: F401
    from PyQt5 import QtWidgets  # noqa: F401
    from tools.jog.profiles import resolve_resource_path
    from tools.jog.ws_bridge import WaistJogWsBridge  # noqa: F401

    for rid in ("x1", "x1l"):
        prof = ensure_robot_profile(rid)
        assert prof.joints, f"{rid} waist joints missing"
        assert prof.home_joints_rad, f"{rid} home_joints_rad missing"
        assert resolve_resource_path(prof.urdf_relpath).is_file(), f"Missing URDF: {prof.urdf_relpath}"
        assert resolve_resource_path(prof.teleop_relpath).is_file(), f"Missing YAML: {prof.teleop_relpath}"
    print("SMOKE_OK x1 x1l", flush=True)
    return 0


def main() -> int:
    _ensure_std_streams()
    _ensure_system_ros_python()
    args = parse_args()
    if getattr(args, "smoke_test", False):
        return _run_smoke_test()
    return run_gui(args)


if __name__ == "__main__":
    raise SystemExit(main())
