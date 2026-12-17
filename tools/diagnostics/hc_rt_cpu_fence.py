#!/usr/bin/env python3
"""Fence non-RT system/SSH/VSCode tasks to 0,8-11 and live camera_driver to 7-11."""
from __future__ import annotations

import os
import sys
import time
from pathlib import Path

PROTECTED_COMMS = {"ecat_task", "humanoid_motion", "control-actor", "hc_tj_marvin_br"}
RT_EXCLUSIVE_CORES = {1, 2, 3, 4}
SYSTEM_FORBIDDEN_CORES = {1, 2, 3, 4, 5, 6, 7}
SAFE_SYSTEM_CORES = {0, 8, 9, 10, 11}
SAFE_COMMON_CORES = {8, 9, 10, 11}
CAM_TARGET = {8, 9, 10, 11}


def sweep_once() -> int:
    moved = 0
    for entry in os.listdir("/proc"):
        if not entry.isdigit():
            continue
        pid = int(entry)
        try:
            pid_aff = set(os.sched_getaffinity(pid))
        except OSError:
            continue
        # Fast path: strictly within {8..11} is safe for non-camera tasks; camera_driver gets expanded to {7..11} below
        p = Path("/proc") / entry
        try:
            raw_cmd = (p / "cmdline").read_bytes()
            if not raw_cmd:
                continue
            cmdline = raw_cmd.replace(b"\x00", b" ").decode("utf-8", errors="replace")
            is_cam_drv = "camera_driver" in cmdline
            if is_cam_drv and pid_aff == CAM_TARGET:
                continue
            if not is_cam_drv and pid_aff <= SAFE_SYSTEM_CORES:
                continue
            is_hc = (
                (not is_cam_drv)
                and (not cmdline.startswith(("sshd:", "bash -c")))
                and any(
                    k in cmdline
                    for k in (
                        "/HC_X1/",
                        "/HC-teleop-robotic/",
                        "middleware.core.",
                        "multiprocessing.spawn",
                        "multiprocessing.resource_tracker",
                        "omnihand_o10_rs485_bridge",
                    )
                )
            )
            tids = [int(t) for t in os.listdir(p / "task") if t.isdigit()]
        except OSError:
            continue
        for tid in tids:
            try:
                cur = set(os.sched_getaffinity(tid))
                if is_cam_drv:
                    if cur != CAM_TARGET:
                        os.sched_setaffinity(tid, CAM_TARGET)
                        moved += 1
                    continue
                forbidden = RT_EXCLUSIVE_CORES if is_hc else SYSTEM_FORBIDDEN_CORES
                if not (cur & forbidden):
                    continue
                comm = (p / "task" / str(tid) / "comm").read_text(encoding="utf-8", errors="replace").strip()
                if comm in PROTECTED_COMMS:
                    continue
                nxt = cur - forbidden
                if nxt:
                    os.sched_setaffinity(tid, nxt)
                    moved += 1
            except OSError:
                pass
    return moved


def main() -> None:
    if hasattr(os, "sched_setaffinity"):
        try:
            os.sched_setaffinity(0, {0})
        except OSError:
            pass
    if "--daemon" in sys.argv:
        while True:
            sweep_once()
            time.sleep(0.5)
    else:
        moved = sweep_once()
        print(f"[hc-rt-cpu-fence] Fenced {moved} user TIDs out of RT/control/dataset cores")


if __name__ == "__main__":
    main()
