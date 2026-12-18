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


def run_gui(args: argparse.Namespace) -> int:
    from PyQt5 import QtWidgets
    from tools.jog.dialog import _select_robot_via_discovery_dialog
    from tools.jog.window import WaistJogWindow

    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)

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

    fastdds_xml = configure_fastdds_environment(robot_ip, domain_id)


    import rclpy
    from tools.jog.bridge import WaistJogRosBridge
    from tools.jog.session import JogSession
    from tools.jog.telemetry import ws_telemetry_worker

    session = JogSession(args, profile, robot_ip, domain_id, http_client,
                         selected_discovery.instance_id if selected_discovery else "", fastdds_xml)
    rclpy.init()
    ros_node = WaistJogRosBridge(session)
    bg_stop = threading.Event()

    def _spin_worker() -> None:
        while not bg_stop.is_set() and rclpy.ok():
            rclpy.spin_once(ros_node, timeout_sec=0.01)

    spin_thread = threading.Thread(target=_spin_worker, daemon=True)
    ws_thread = threading.Thread(target=ws_telemetry_worker, args=(session, ros_node, bg_stop), daemon=True)
    spin_thread.start()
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
        for thread in (spin_thread, ws_thread):
            thread.join(timeout=max(0.0, deadline - time.monotonic()))
        ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if fastdds_xml and Path(fastdds_xml).name.startswith("hc_waist_jog_fastdds_"):
            Path(fastdds_xml).unlink(missing_ok=True)
            os.environ.pop("FASTRTPS_DEFAULT_PROFILES_FILE", None)

    if switch_target is not None:
        t_pid, t_ip, t_dom, t_port = switch_target
        new_argv = [sys.executable, str(Path(__file__).resolve()), "--robot-ip", t_ip, "--http-port", str(t_port)]
        if t_pid:
            new_argv.extend(["--robot", t_pid])
        if t_dom is not None:
            new_argv.extend(["--domain-id", str(t_dom)])
        if args.speed_deg_s and args.speed_deg_s > 0:
            new_argv.extend(["--speed-deg-s", str(args.speed_deg_s)])
        os.execv(sys.executable, new_argv)

    return int(exit_code)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="HC 全身单关节点动控制上位机（支持头显同款 UDP 5006 广播发现与多机器人切换）"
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
    return parser.parse_args(argv)


def _ensure_system_ros_python() -> None:
    """自动切换到带 PyQt5 + ROS 2 Humble 环境的系统 Python，避免 conda 环境缺包报错。"""
    if os.environ.get("_HC_WAIST_JOG_BOOTSTRAPPED") == "1":
        return
    sys_py = Path("/usr/bin/python3")
    ros_setup = Path("/opt/ros/humble/setup.bash")
    need_reexec = sys_py.is_file() and Path(sys.executable).resolve() != sys_py.resolve()
    need_ros = ros_setup.is_file() and "AMENT_PREFIX_PATH" not in os.environ
    if need_reexec or need_ros:
        import shlex

        py_bin = str(sys_py) if sys_py.is_file() else shlex.quote(sys.executable)
        script = shlex.quote(str(Path(__file__).resolve()))
        forwarded = " ".join(shlex.quote(a) for a in sys.argv[1:])
        bash_cmd = (
            "export _HC_WAIST_JOG_BOOTSTRAPPED=1; "
            "if [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi; "
            f"exec {py_bin} {script} {forwarded}"
        )
        os.execv("/bin/bash", ["/bin/bash", "-c", bash_cmd])


def main() -> int:
    _ensure_system_ros_python()
    args = parse_args()
    return run_gui(args)


if __name__ == "__main__":
    raise SystemExit(main())
