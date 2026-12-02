import asyncio
import json
import os
from pathlib import Path
import pwd
import shutil
import socket
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

from middleware.platform_device import ssh_tunnel as tunnel


class DeviceTunnelTests(unittest.IsolatedAsyncioTestCase):
    async def test_direct_and_external_only_modes_do_not_spawn(self):
        for cfg, want in (({}, None), ({"api_unix_socket": "/external.sock"}, "/external.sock")):
            with patch.object(tunnel, "_monitor", side_effect=AssertionError):
                async with tunnel.device_api_socket(cfg) as route:
                    self.assertEqual(route, want)

    def test_invalid_fields(self):
        for cfg in ({"api_ssh_config": "/foo"}, {"api_ssh_host": "machine"},
                    {"api_ssh_host": "-V", "api_unix_socket": "/foo"},
                    {"api_ssh_host": "user@machine", "api_unix_socket": "/foo"},
                    {"api_ssh_host": "ok", "api_unix_socket": "foo"},
                    {"api_ssh_host": "ok", "api_unix_socket": "/foo", "api_ssh_config": "conf"}):
            with self.subTest(cfg=cfg), self.assertRaises(ValueError):
                tunnel.validate_ssh_binding(cfg)

    async def test_existing_socket_reused_without_profile_or_child(self):
        with tempfile.TemporaryDirectory() as temp:
            external = Path(temp) / "external.sock"
            with socket.socket(socket.AF_UNIX) as listener:
                listener.bind(str(external))
                listener.listen()
                inode = external.stat().st_ino
                cfg = dict(api_ssh_host="test", api_unix_socket=str(external),
                           api_ssh_config="/missing-config")
                with patch.object(tunnel, "_spawn_forward", side_effect=AssertionError):
                    async with tunnel.device_api_socket(cfg) as route:
                        await asyncio.sleep(0.02)
                        self.assertEqual(Path(route).resolve(), external)
                        self.assertTrue(tunnel._listening(Path(route)))
                self.assertEqual(external.stat().st_ino, inode)
                self.assertFalse(os.path.lexists(route))

    def test_wrong_forward_extra_forward_and_command_hooks(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            config = root / "config"
            external = root / "external.sock"
            cfg = dict(api_ssh_host="fixture", api_unix_socket=str(external), api_ssh_config=str(config))
            for extra in ("LocalForward /different.sock 127.0.0.1:1",
                          f"LocalForward {external} 127.0.0.1:1\n  DynamicForward 8080",
                          f"LocalForward {external} 127.0.0.1:1\n  RemoteForward 8222 127.0.0.1:2222",
                          "Match exec true", "Include /etc/ssh/ssh_config", "LocalCommand true"):
                with self.subTest(extra=extra), tempfile.TemporaryDirectory(dir=root) as work:
                    config.write_text(f"Host fixture\n  {extra}\n")
                    config.chmod(0o600)
                    with self.assertRaises(ValueError):
                        tunnel._ssh_command(cfg, Path(work))

    async def test_cancel_during_dial_and_parent_death_stop_only_our_process_group(self):
        # Hold the SSH banner on an isolated loopback server: the SSH client is alive
        # and has not published a socket when the agent receives cancellation or SIGKILL.
        waiting = asyncio.Queue()
        done = asyncio.Event()

        async def hold(reader, writer):
            waiting.put_nowait(True)
            try:
                await reader.read()
            finally:
                writer.close()
                await writer.wait_closed()
                done.set()

        server = await asyncio.start_server(hold, "127.0.0.1", 0)
        self.addAsyncCleanup(server.wait_closed)
        self.addCleanup(server.close)
        port = server.sockets[0].getsockname()[1]

        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            external = root / "external.sock"
            config = root / "config"
            config.write_text(f"Host fixture\n  HostName 127.0.0.1\n  Port {port}\n"
                              f"  LocalForward {external} 127.0.0.1:1\n")
            config.chmod(0o600)
            cfg = dict(api_ssh_host="fixture", api_unix_socket=str(external), api_ssh_config=str(config))
            children = []
            real_spawn = tunnel._spawn_forward

            def record(command):
                children.append(real_spawn(command))
                return children[-1]

            with patch.object(tunnel, "_spawn_forward", record):
                async with tunnel.device_api_socket(cfg) as route:
                    await asyncio.wait_for(waiting.get(), 5)
                await asyncio.wait_for(done.wait(), 3)
                self.assertFalse(os.path.lexists(route))
                self.assertIsNotNone(children[0].poll())
            done.clear()
            # Place the temporary route in our fixture so abrupt termination cannot leave test files.
            source = """
import asyncio, json, os, sys, tempfile
from pathlib import Path
from unittest.mock import patch
from middleware.platform_device import ssh_tunnel as t
cfg, root = json.loads(sys.argv[1]), Path(sys.argv[2])
create = tempfile.TemporaryDirectory
def directory(*args, **kwargs):
    if kwargs.get("dir") == "/tmp":
        kwargs["dir"] = root
    return create(*args, **kwargs)
spawn = t._spawn_forward
def record(argv):
    proc = spawn(argv)
    (root / "group").write_text(str(proc.pid))
    return proc
async def run():
    with patch.object(t, "_spawn_forward", record), patch.object(tempfile, "TemporaryDirectory", directory):
        async with t.device_api_socket(cfg):
            await asyncio.sleep(60)
asyncio.run(run())
"""
            process = subprocess.Popen([sys.executable, "-c", source, json.dumps(cfg), str(root)],
                                       stdin=subprocess.DEVNULL)
            try:
                await asyncio.wait_for(waiting.get(), 5)
                group = int((root / "group").read_text())
                process.kill()
                await asyncio.to_thread(process.wait, 3)
                await asyncio.wait_for(done.wait(), 4)
                for _ in range(60):
                    live = []
                    for entry in Path("/proc").glob("[0-9]*/stat"):
                        try:
                            state, _, grp, *_ = entry.read_text().rsplit(")", 1)[1].split()
                            if int(grp) == group and state != "Z":
                                live.append(entry)
                        except (FileNotFoundError, ProcessLookupError):
                            continue
                    if not live:
                        break
                    await asyncio.sleep(0.05)
                self.assertFalse(live)
                self.assertFalse(os.path.lexists(external))
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait(3)

    @unittest.skipUnless(shutil.which("ssh-keygen") and Path("/usr/sbin/sshd").exists(),
                         "requires a local OpenSSH server")
    async def test_real_cold_start_recovery_external_replacement_and_exit(self):
        async def echo(reader, writer):
            try:
                writer.write(await reader.readline())
                await writer.drain()
            finally:
                writer.close()
                await writer.wait_closed()

        async def wait_for(check):
            async def poll():
                while not check():
                    await asyncio.sleep(0.04)
            await asyncio.wait_for(poll(), timeout=12)

        async def send_line(route):
            reader, writer = await asyncio.open_unix_connection(route)
            try:
                writer.write(b"device-api-test\n")
                await writer.drain()
                self.assertEqual(await asyncio.wait_for(reader.readline(), 3), b"device-api-test\n")
            finally:
                writer.close()
                await writer.wait_closed()

        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            external = root / "external.sock"
            # A stale listener from another owner may never be unlinked, even after a failed start.
            with socket.socket(socket.AF_UNIX) as stale:
                stale.bind(str(external))
            inode = external.stat().st_ino
            for name in ("host", "client"):
                subprocess.run(["ssh-keygen", "-q", "-t", "ed25519", "-N", "", "-f", str(root / name)],
                               check=True, stdin=subprocess.DEVNULL)
            with socket.socket() as port_probe:
                port_probe.bind(("127.0.0.1", 0))
                ssh_port = port_probe.getsockname()[1]
            server = await asyncio.start_server(echo, "127.0.0.1", 0)
            self.addAsyncCleanup(server.wait_closed)
            self.addCleanup(server.close)
            api_port = server.sockets[0].getsockname()[1]
            (root / "known_hosts").write_text(f"[127.0.0.1]:{ssh_port} " + (root / "host.pub").read_text())
            (root / "sshd").write_text(
                f"ListenAddress 127.0.0.1\nPort {ssh_port}\nHostKey {root}/host\n"
                f"AuthorizedKeysFile {root}/client.pub\nPidFile {root}/pid\nStrictModes no\n"
                "UsePAM no\nPasswordAuthentication no\nKbdInteractiveAuthentication no\n")
            config = root / "config"
            config.write_text(
                f"Host fixture\n  HostName 127.0.0.1\n  Port {ssh_port}\n"
                f"  User {pwd.getpwuid(os.getuid()).pw_name}\n  IdentityFile {root}/client\n"
                f"  IdentitiesOnly yes\n  UserKnownHostsFile {root}/known_hosts\n"
                f"  LocalForward {external} 127.0.0.1:{api_port}\n")
            config.chmod(0o600)
            cfg = dict(api_ssh_host="fixture", api_unix_socket=str(external), api_ssh_config=str(config))
            started = []
            real_spawn = tunnel._spawn_forward

            def spawn(argv):
                started.append(real_spawn(argv))
                return started[-1]

            with patch.object(tunnel, "_CHECK_SECONDS", 0.05), patch.object(tunnel, "_spawn_forward", spawn):
                async with tunnel.device_api_socket(cfg) as route:
                    await wait_for(lambda: started and started[0].poll() is not None)
                    self.assertEqual(external.stat().st_ino, inode)
                    sshd = subprocess.Popen(["/usr/sbin/sshd", "-D", "-f", str(root / "sshd")],
                                            stdin=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    try:
                        await wait_for(lambda: tunnel._listening(Path(route)))
                        await send_line(route)
                        self.assertEqual(external.stat().st_ino, inode)
                        first = Path(route).resolve()
                        started[-1].terminate()
                        await wait_for(lambda: Path(route).resolve() != first and tunnel._listening(Path(route)))
                        await send_line(route)
                        self.assertGreaterEqual(len(started), 3)
                        # The external owner replaces its own stale socket.
                        external.unlink()
                        published = await asyncio.start_unix_server(echo, external)
                        try:
                            await wait_for(lambda: Path(route).resolve() == external and
                                           all(p.poll() is not None for p in started))
                            await send_line(route)
                        finally:
                            published.close()
                            await published.wait_closed()
                        await wait_for(lambda: Path(route).resolve() != external and tunnel._listening(Path(route)))
                        await send_line(route)
                    finally:
                        sshd.terminate()
                        sshd.wait(5)
                self.assertFalse(os.path.lexists(route))
                self.assertTrue(all(p.poll() is not None for p in started))


if __name__ == "__main__":
    unittest.main()
