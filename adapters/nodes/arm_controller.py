#!/usr/bin/env python3
from __future__ import annotations

import argparse
import os
import sys
import threading
from pathlib import Path
import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[2]
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy._rclpy_pybind11 import RCLError

def default_teleop_config() -> str:
    root = Path(__file__).resolve().parents[2]
    profile_cfg = root / "adapters" / "robots" / "x1" / "arm_teleop.yaml"
    if profile_cfg.is_file():
        return str(profile_cfg)
    return str(root / "arm_teleop.yaml")


def main() -> None:
    parser = argparse.ArgumentParser(description="Profile-driven VR relative-pose teleop")
    parser.add_argument(
        "--config",
        default=default_teleop_config(),
    )
    parser.add_argument(
        "--backend",
        choices=("v23", "generic", "motion"),
        help="override control.backend from YAML",
    )
    args, ros_args = parser.parse_known_args()
    from adapters.core.arm_teleop_node import (
        RobotArmTeleopNode,
        is_cpp_full_body_mode_enabled,
    )
    from middleware.core.control.ros_executor import create_single_threaded_executor

    if hasattr(sys, "setswitchinterval"):
        try:
            sys.setswitchinterval(0.001)
        except ValueError:
            pass
    cpp_full_body_mode = False
    try:
        with Path(args.config).expanduser().resolve().open(encoding="utf-8") as stream:
            raw_cfg = yaml.safe_load(stream) or {}
        cpp_full_body_mode = is_cpp_full_body_mode_enabled(raw_cfg, backend=args.backend)
    except Exception:
        cpp_full_body_mode = False

    rclpy.init(args=ros_args)
    node = None
    command_node = None
    aux_node = None
    executor = None
    command_executor = None
    aux_executor = None
    command_thread = None
    aux_thread = None
    try:
        if not cpp_full_body_mode:
            command_node = rclpy.create_node(
                "hc_robot_vr_teleop_cmd",
                enable_rosout=False,
                start_parameter_services=False,
            )
            aux_node = rclpy.create_node(
                "hc_robot_vr_teleop_aux",
                enable_rosout=False,
                start_parameter_services=False,
            )
        node = RobotArmTeleopNode(
            args.config,
            backend=args.backend,
            command_node=command_node,
            aux_node=aux_node,
        )
        if command_node is not None:
            command_executor = create_single_threaded_executor()
            command_executor.add_node(command_node)
        if aux_node is not None:
            aux_executor = create_single_threaded_executor()
            aux_executor.add_node(aux_node)
        executor = create_single_threaded_executor()
        executor.add_node(node)
        import gc

        gc.collect()
        if hasattr(gc, "freeze"):
            gc.freeze()
        gc.set_threshold(50000, 20, 20)
        if command_executor is not None:
            command_thread = threading.Thread(
                target=command_executor.spin,
                name="arm-command-executor",
                daemon=True,
            )
            command_thread.start()
        if aux_executor is not None:
            aux_thread = threading.Thread(
                target=aux_executor.spin,
                name="arm-aux-executor",
                daemon=True,
            )
            aux_thread.start()
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException, RCLError):
        pass
    finally:
        for ex, th, nd in (
            (command_executor, command_thread, command_node),
            (aux_executor, aux_thread, aux_node),
        ):
            if ex is not None:
                ex.shutdown(timeout_sec=1.0)
                if nd is not None:
                    ex.remove_node(nd)
            if th is not None:
                th.join(timeout=1.0)
        if executor is not None:
            executor.shutdown(timeout_sec=1.0)
            if node is not None:
                executor.remove_node(node)
        # Close RobotArmTeleopNode (and its QosEventObserver) before destroying
        # helper nodes so moved waitables restore cleanly first.
        if node is not None:
            node.destroy_node()
        if aux_node is not None:
            aux_node.destroy_node()
        if command_node is not None:
            command_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
