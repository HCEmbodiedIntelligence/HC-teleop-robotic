"""Own one isolated process group and stop it when its launching shell disappears."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def group_members(group):
    members = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            fields = (entry / 'stat').read_text().rsplit(')', 1)[1].split()
            if int(fields[2]) == group and fields[0] != 'Z':
                members.append(int(entry.name))
        except (OSError, ValueError, IndexError):
            pass
    return members


def _enter_target_slice(slice_unit, tag):
    if not slice_unit:
        return False
    repo_root = str(Path(__file__).resolve().parents[2])
    if repo_root not in sys.path:
        sys.path.insert(0, repo_root)
    try:
        from tools.runtime.process_policy import enter_systemd_slice

        return enter_systemd_slice(slice_unit, tag=tag or 'supervised')
    except Exception:
        return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--parent', type=int, required=True)
    parser.add_argument('--grace', type=float, default=3.0)
    parser.add_argument('--pass-fd', type=int)
    parser.add_argument(
        '--slice',
        choices=('hc-rt.slice', 'hc-support.slice', 'hc-media.slice', 'hc-background.slice'),
        default='',
    )
    parser.add_argument('--slice-tag', default='')
    parser.add_argument('command', nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ['--'] else args.command
    if not command or args.grace <= 0:
        parser.error('command and positive grace required')
    if os.getpgrp() != os.getpid():
        os.setsid()
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    def _close_pass_fd():
        if args.pass_fd is not None and args.pass_fd >= 3:
            try:
                os.close(args.pass_fd)
            except OSError:
                pass

    if stopping or os.getppid() != args.parent:
        _close_pass_fd()
        return 1
    if args.slice:
        # Enter the target systemd cgroup v2 slice BEFORE spawning `child` so
        # the child (and all threads it creates) inherit the slice from instruction 0.
        tag = args.slice_tag or Path(command[0]).name
        _enter_target_slice(args.slice, tag)
    if stopping or os.getppid() != args.parent:
        _close_pass_fd()
        return 1
    if args.pass_fd is None:
        child = subprocess.Popen(command)
    else:
        if args.pass_fd < 3:
            parser.error('only an inherited application descriptor may be forwarded')
        try:
            child = subprocess.Popen(command, pass_fds=(args.pass_fd,))
        finally:
            os.close(args.pass_fd)
    try:
        while child.poll() is None and not stopping and os.getppid() == args.parent:
            time.sleep(0.1)
    finally:
        # Own group only. No process-name matching and no external driver signals.
        os.killpg(os.getpgrp(), signal.SIGTERM)
        deadline = time.monotonic() + args.grace
        while time.monotonic() < deadline:
            child.poll()
            if not group_members(os.getpgrp()):
                break
            time.sleep(0.05)
        for pid in group_members(os.getpgrp()):
            try:
                os.kill(pid, signal.SIGKILL)
            except OSError:
                pass
        child.wait()
    return child.returncode if child.returncode >= 0 else 128 - child.returncode


if __name__ == '__main__':
    raise SystemExit(main())
