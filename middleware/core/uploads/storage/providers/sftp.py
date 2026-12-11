"""SFTP / SSH storage provider (password or inline/managed private key auth, host-key verification, session reuse)."""
from __future__ import annotations

import base64
from datetime import datetime, timezone
import hashlib
import hmac
import io
import os
from pathlib import Path
import stat as stat_mod
import tempfile
import threading
from typing import Any

import paramiko

from ..base import (
    CheckpointSaver,
    ConnectionResult,
    FieldSpec,
    PresetSpec,
    ProgressCallback,
    ProviderCapabilities,
    ProviderSpec,
    RemoteEntry,
    StorageError,
    StorageProvider,
    UploadResult,
    normalize_remote_path,
)

_KNOWN_HOSTS_LOCK = threading.Lock()


def _managed_keys_dir() -> Path:
    raw = os.environ.get("HC_SFTP_KEYS_DIR", "").strip()
    if raw:
        return Path(raw).expanduser()
    return Path.home() / ".config" / "hc_teleop" / "sftp_keys"


def _load_managed_key_text(spec_name: str) -> str:
    name = spec_name.strip()
    if (
        not name
        or name.startswith(".")
        or "/" in name
        or "\\" in name
        or ".." in name
        or "~" in name
        or "\x00" in name
    ):
        raise StorageError(
            "SFTP_KEY_PATH_FORBIDDEN",
            "受管私钥名称无效，仅允许传入受管密钥目录内的单层文件名",
            status=400,
        )
    base_dir = _managed_keys_dir().resolve()
    candidate = base_dir / name
    if candidate.is_symlink():
        raise StorageError(
            "SFTP_KEY_PATH_FORBIDDEN",
            "出于安全限制，禁止使用符号链接私钥文件",
            status=400,
        )
    resolved = candidate.resolve()
    try:
        inside = resolved.is_relative_to(base_dir)
    except AttributeError:
        inside = str(resolved).startswith(str(base_dir) + os.sep)
    if not inside:
        raise StorageError(
            "SFTP_KEY_PATH_FORBIDDEN",
            "出于安全限制，禁止越出受管密钥目录读取私钥",
            status=400,
        )
    if not resolved.is_file():
        raise StorageError(
            "SFTP_KEY_INVALID",
            f"受管私钥文件不存在：{name}",
            status=400,
        )
    return resolved.read_text(encoding="utf-8")


def _load_private_key(key_text: str, passphrase: str | None) -> paramiko.PKey:
    text = str(key_text or "").strip()
    if not text:
        raise StorageError("SFTP_KEY_INVALID", "SSH 私钥内容为空", status=400)
    if text.startswith("managed:"):
        text = _load_managed_key_text(text[len("managed:") :])
    elif not text.startswith("-----BEGIN"):
        raise StorageError(
            "SFTP_KEY_PATH_FORBIDDEN",
            "出于安全限制，禁止通过路径读取宿主机任意私钥文件；请直接粘贴 PEM 私钥文本或使用受管密钥 (managed:<文件名>)",
            status=400,
        )
    errors: list[str] = []
    for key_cls in (paramiko.Ed25519Key, paramiko.RSAKey, paramiko.ECDSAKey):
        try:
            return key_cls.from_private_key(io.StringIO(text), password=passphrase or None)
        except Exception as exc:
            errors.append(str(exc))
    raise StorageError("SFTP_KEY_INVALID", f"无法解析 SSH 私钥：{errors[-1] if errors else ''}")


def _key_fingerprint_sha256(key: paramiko.PKey) -> str:
    digest = hashlib.sha256(key.asbytes()).digest()
    encoded = base64.b64encode(digest).decode("ascii").rstrip("=")
    return f"SHA256:{encoded}"


def _normalize_fingerprint(fp: str) -> str:
    val = str(fp or "").strip()
    if val.lower().startswith("sha256:"):
        val = "SHA256:" + val[7:].rstrip("=")
    return val


def _host_key_entry_name(host: str, port: int) -> str:
    return host if int(port) == 22 else f"[{host}]:{int(port)}"


def _known_hosts_path(config: dict[str, Any]) -> Path:
    override = str(config.get("_known_hosts_path") or "").strip()
    if override:
        return Path(override).expanduser()
    env_path = os.environ.get("HC_SFTP_KNOWN_HOSTS", "").strip()
    if env_path:
        return Path(env_path).expanduser()
    return Path.home() / ".config" / "hc_teleop" / "sftp_known_hosts"


def _persist_host_key(known_hosts_path: Path, hostname: str, key: paramiko.PKey) -> None:
    with _KNOWN_HOSTS_LOCK:
        known_hosts_path.parent.mkdir(parents=True, exist_ok=True)
        host_keys = paramiko.HostKeys()
        if known_hosts_path.is_file():
            host_keys.load(str(known_hosts_path))
        host_keys.add(hostname, key.get_name(), key)
        fd, tmp_name = tempfile.mkstemp(
            prefix=f".{known_hosts_path.name}.tmp-", dir=str(known_hosts_path.parent)
        )
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                for entry in host_keys._entries:
                    line = entry.to_line()
                    if line:
                        handle.write(line)
                handle.flush()
                os.fsync(handle.fileno())
            os.chmod(tmp_name, 0o600)
            os.replace(tmp_name, known_hosts_path)
        finally:
            if os.path.exists(tmp_name):
                os.unlink(tmp_name)


class _ManagedKnownHostsPolicy(paramiko.MissingHostKeyPolicy):
    """Strict known_hosts verification with explicit fingerprint check or opt-in TOFU."""

    def __init__(
        self,
        known_hosts_path: Path,
        *,
        expected_fingerprint: str = "",
        trust_on_first_use: bool = False,
    ) -> None:
        self.known_hosts_path = known_hosts_path
        self.expected_fingerprint = _normalize_fingerprint(expected_fingerprint)
        self.trust_on_first_use = bool(trust_on_first_use)

    def missing_host_key(
        self, client: paramiko.SSHClient, hostname: str, key: paramiko.PKey
    ) -> None:
        actual_fp = _key_fingerprint_sha256(key)
        existing = client.get_host_keys().lookup(hostname)
        if existing:
            raise StorageError(
                "SFTP_HOST_KEY_MISMATCH",
                f"SFTP 主机 {hostname} 公钥类型/指纹与已信任记录冲突（实际 {actual_fp}），已拒绝连接",
                retryable=False,
            )
        if self.expected_fingerprint:
            if not hmac.compare_digest(
                _normalize_fingerprint(actual_fp), self.expected_fingerprint
            ):
                raise StorageError(
                    "SFTP_HOST_KEY_MISMATCH",
                    f"SFTP 主机 {hostname} 公钥指纹不匹配：期望 {self.expected_fingerprint}，实际 {actual_fp}",
                    retryable=False,
                )
            _persist_host_key(self.known_hosts_path, hostname, key)
            client.get_host_keys().add(hostname, key.get_name(), key)
            return
        if self.trust_on_first_use:
            _persist_host_key(self.known_hosts_path, hostname, key)
            client.get_host_keys().add(hostname, key.get_name(), key)
            return
        raise StorageError(
            "SFTP_HOST_KEY_UNKNOWN",
            f"未知 SFTP 主机 {hostname}，公钥指纹为 {actual_fp}；请在配置中填写「主机公钥指纹」或启用首次信任 (TOFU)",
            retryable=False,
        )


class SftpProvider(StorageProvider):
    """SFTP provider for uploading directly to GPU training clusters or SSH/NAS hosts."""

    spec = ProviderSpec(
        id="sftp",
        name="SFTP / SSH 服务器",
        category="protocol",
        description="通过 SSH/SFTP 直传至内网 GPU 训练服务器、工作站或 NAS，支持密码/内联私钥认证、主机指纹校验与断点续传。",
        auth_mode="credentials",
        capabilities=ProviderCapabilities(
            multipart=False,
            resumable=True,
            browse_dirs=True,
            mkdir=True,
            quota=False,
        ),
        presets=[
            PresetSpec(
                id="gpu_server",
                name="内网 GPU 训练服务器",
                description="直传至训练机数据目录（如 /data/teleop_datasets）",
                values={"port": 22, "base_path": "/data/teleop_datasets"},
            ),
            PresetSpec(
                id="nas_sftp",
                name="NAS SFTP 服务",
                description="群晖 / 飞牛 / TrueNAS 等开启 SFTP",
                values={"port": 22, "base_path": "/teleop_datasets"},
            ),
        ],
        fields=[
            FieldSpec(
                name="host",
                label="主机地址 (Host / IP)",
                type="text",
                required=True,
                placeholder="192.168.1.50 或 gpu.internal",
            ),
            FieldSpec(
                name="port",
                label="SSH 端口",
                type="number",
                required=True,
                default=22,
            ),
            FieldSpec(
                name="username",
                label="SSH 用户名",
                type="text",
                required=True,
                placeholder="ubuntu / root / trainer",
            ),
            FieldSpec(
                name="password",
                label="SSH 密码",
                type="password",
                secret=True,
                default="",
                placeholder="密码认证时填写（私钥认证可留空）",
            ),
            FieldSpec(
                name="private_key",
                label="SSH 私钥内容（或受管密钥名）",
                type="textarea",
                secret=True,
                default="",
                placeholder="粘贴 -----BEGIN ... 私钥文本，或填 managed:key_name",
                advanced=True,
            ),
            FieldSpec(
                name="key_passphrase",
                label="私钥口令 (Passphrase)",
                type="password",
                secret=True,
                default="",
                advanced=True,
            ),
            FieldSpec(
                name="host_key_fingerprint",
                label="主机公钥指纹 (SHA256)",
                type="text",
                default="",
                placeholder="SHA256:...（首次连接未知主机时用于校验）",
                advanced=True,
            ),
            FieldSpec(
                name="trust_on_first_use",
                label="首次连接自动信任主机指纹 (TOFU)",
                type="boolean",
                default=False,
                advanced=True,
            ),
            FieldSpec(
                name="base_path",
                label="默认上传目录",
                type="text",
                required=True,
                default="/tmp/teleop_datasets",
                placeholder="/data/teleop_datasets",
            ),
        ],
    )

    def __init__(
        self,
        config: dict[str, Any],
        tokens: dict[str, Any] | None = None,
        *,
        on_tokens_updated=None,
    ) -> None:
        super().__init__(config, tokens, on_tokens_updated=on_tokens_updated)
        self._conn_lock = threading.RLock()
        self._client: paramiko.SSHClient | None = None
        self._sftp: paramiko.SFTPClient | None = None

    def close(self) -> None:
        with self._conn_lock:
            self._reset_session_locked()

    def __enter__(self) -> SftpProvider:
        return self

    def __exit__(self, *_exc: object) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass

    def _reset_session_locked(self) -> None:
        sftp = self._sftp
        client = self._client
        self._sftp = None
        self._client = None
        if sftp is not None:
            try:
                sftp.close()
            except Exception:
                pass
        if client is not None:
            try:
                client.close()
            except Exception:
                pass

    def _is_session_alive_locked(self) -> bool:
        if self._client is None or self._sftp is None:
            return False
        try:
            transport = self._client.get_transport()
            if transport is None or not transport.is_active():
                return False
            chan = self._sftp.get_channel()
            if chan is not None and chan.closed:
                return False
            return True
        except Exception:
            return False

    def _acquire_session_locked(self) -> tuple[paramiko.SSHClient, paramiko.SFTPClient, bool]:
        if self._is_session_alive_locked():
            return self._client, self._sftp, True  # type: ignore[return-value]
        self._reset_session_locked()
        client, sftp = self._connect()
        self._client = client
        self._sftp = sftp
        return client, sftp, False

    def _acquire_session(self) -> tuple[paramiko.SSHClient, paramiko.SFTPClient, bool]:
        with self._conn_lock:
            return self._acquire_session_locked()

    def _connect(self) -> tuple[paramiko.SSHClient, paramiko.SFTPClient]:
        host = str(self.config["host"]).strip()
        port = int(self.config.get("port") or 22)
        username = str(self.config["username"]).strip()
        password = str(self.config.get("password") or "")
        key_text = str(self.config.get("private_key") or "")
        passphrase = str(self.config.get("key_passphrase") or "")
        expected_fp = _normalize_fingerprint(
            str(self.config.get("host_key_fingerprint") or "")
        )
        trust_on_first_use = bool(self.config.get("trust_on_first_use", False))

        pkey = _load_private_key(key_text, passphrase) if key_text else None
        if not password and pkey is None:
            raise StorageError("SFTP_AUTH_REQUIRED", "请填写 SFTP 密码或私钥", status=400)

        kh_path = _known_hosts_path(self.config)
        client = paramiko.SSHClient()
        if kh_path.is_file():
            client.load_host_keys(str(kh_path))
        client.set_missing_host_key_policy(
            _ManagedKnownHostsPolicy(
                kh_path,
                expected_fingerprint=expected_fp,
                trust_on_first_use=trust_on_first_use,
            )
        )
        try:
            client.connect(
                hostname=host,
                port=port,
                username=username,
                password=password if password and pkey is None else None,
                pkey=pkey,
                timeout=15,
                auth_timeout=15,
                banner_timeout=15,
                look_for_keys=False,
                allow_agent=False,
            )
            if expected_fp:
                transport = client.get_transport()
                remote_key = transport.get_remote_server_key() if transport else None
                if remote_key is not None:
                    actual_fp = _key_fingerprint_sha256(remote_key)
                    if not hmac.compare_digest(_normalize_fingerprint(actual_fp), expected_fp):
                        raise StorageError(
                            "SFTP_HOST_KEY_MISMATCH",
                            f"SFTP 主机 {_host_key_entry_name(host, port)} 公钥指纹不匹配：期望 {expected_fp}，实际 {actual_fp}",
                            retryable=False,
                        )
            sftp = client.open_sftp()
            return client, sftp
        except StorageError:
            client.close()
            raise
        except paramiko.BadHostKeyException as exc:
            client.close()
            actual_fp = _key_fingerprint_sha256(exc.key)
            expected_saved = _key_fingerprint_sha256(exc.expected_key)
            raise StorageError(
                "SFTP_HOST_KEY_MISMATCH",
                f"SFTP 主机 {exc.hostname} 公钥指纹冲突：已信任 {expected_saved}，实际 {actual_fp}，已拒绝连接",
                retryable=False,
            ) from exc
        except paramiko.AuthenticationException as exc:
            client.close()
            raise StorageError("SFTP_AUTH_FAILED", f"SFTP 认证失败：{exc}") from exc
        except Exception as exc:
            client.close()
            raise StorageError(
                "SFTP_CONNECT_FAILED", f"连接 SFTP 服务器失败：{exc}", retryable=True
            ) from exc

    def _resolve_path(self, _sftp: paramiko.SFTPClient, remote_path: str) -> str:
        return normalize_remote_path(remote_path, leading_slash=True)

    def _ensure_dir_with_sftp(self, sftp: paramiko.SFTPClient, remote_path: str) -> None:
        clean = self._resolve_path(sftp, remote_path)
        if clean == "/":
            return
        parts = [p for p in clean.split("/") if p]
        current = ""
        for part in parts:
            current += "/" + part
            try:
                info = sftp.stat(current)
                if not stat_mod.S_ISDIR(info.st_mode or 0):
                    raise StorageError("SFTP_NOT_A_DIR", f"远端路径不是目录：{current}")
            except FileNotFoundError:
                try:
                    sftp.mkdir(current)
                except OSError as exc:
                    raise StorageError(
                        "SFTP_MKDIR_FAILED", f"创建远端目录 {current} 失败：{exc}"
                    ) from exc

    def _run_with_session(self, fn):
        with self._conn_lock:
            for attempt in range(2):
                _client, sftp, reused = self._acquire_session_locked()
                try:
                    return fn(sftp)
                except (EOFError, OSError, paramiko.SSHException) as exc:
                    self._reset_session_locked()
                    if reused and attempt == 0:
                        continue
                    raise StorageError(
                        "SFTP_IO_ERROR", f"SFTP 操作失败：{exc}", retryable=True
                    ) from exc

    def test_connection(self) -> ConnectionResult:
        base_path = normalize_remote_path(
            str(self.config.get("base_path") or "/"), leading_slash=True
        )

        def _check(sftp: paramiko.SFTPClient) -> str:
            try:
                sftp.stat(base_path)
                return f"目录 {base_path} 可访问"
            except FileNotFoundError:
                return f"目录 {base_path} 尚未创建（上传时自动建立）"

        suffix = self._run_with_session(_check)
        return ConnectionResult(
            ok=True,
            account=f"{self.config['username']}@{self.config['host']}:{self.config.get('port', 22)}",
            message=f"SFTP 连接成功，{suffix}",
        )

    def list_dir(self, remote_path: str = "/") -> list[RemoteEntry]:
        def _list(sftp: paramiko.SFTPClient) -> list[RemoteEntry]:
            clean = self._resolve_path(sftp, remote_path)
            try:
                attrs = sftp.listdir_attr(clean)
            except FileNotFoundError:
                return []
            entries: list[RemoteEntry] = []
            for item in attrs:
                is_dir = stat_mod.S_ISDIR(item.st_mode or 0)
                full = (
                    f"{clean.rstrip('/')}/{item.filename}"
                    if clean != "/"
                    else f"/{item.filename}"
                )
                mtime = (
                    datetime.fromtimestamp(item.st_mtime, tz=timezone.utc).isoformat()
                    if item.st_mtime
                    else ""
                )
                entries.append(
                    RemoteEntry(
                        name=item.filename,
                        path=full,
                        is_dir=is_dir,
                        size=0 if is_dir else int(item.st_size or 0),
                        modified_at=mtime,
                    )
                )
            entries.sort(key=lambda entry: (not entry.is_dir, entry.name.lower()))
            return entries

        return self._run_with_session(_list)

    def ensure_dir(self, remote_path: str) -> None:
        self._run_with_session(lambda sftp: self._ensure_dir_with_sftp(sftp, remote_path))

    def upload_file(
        self,
        local_path: Path,
        remote_path: str,
        *,
        progress_cb: ProgressCallback | None = None,
        cancel_event: threading.Event | None = None,
        pause_event: threading.Event | None = None,
        checkpoint: dict[str, Any] | None = None,
        save_checkpoint: CheckpointSaver | None = None,
    ) -> UploadResult:
        self._check_abort(cancel_event, pause_event)
        total_size = local_path.stat().st_size
        clean = normalize_remote_path(remote_path, leading_slash=True)
        parent = clean.rsplit("/", 1)[0] or "/"
        part_path = clean + ".hc_upload.part"
        chunk_size = 512 * 1024

        with self._conn_lock:
            for attempt in range(2):
                _client, sftp, reused = self._acquire_session_locked()
                wrote_bytes = False
                try:
                    self._ensure_dir_with_sftp(sftp, parent)
                    resume_offset = 0
                    if checkpoint and checkpoint.get("part_path") == part_path:
                        try:
                            remote_stat = sftp.stat(part_path)
                            if 0 <= int(remote_stat.st_size or 0) <= total_size:
                                resume_offset = int(remote_stat.st_size or 0)
                        except FileNotFoundError:
                            resume_offset = 0

                    if save_checkpoint:
                        save_checkpoint({"part_path": part_path, "offset": resume_offset})
                    if progress_cb:
                        progress_cb(resume_offset, total_size)

                    mode = "ab" if resume_offset > 0 else "wb"
                    sent = resume_offset
                    with local_path.open("rb") as src, sftp.open(part_path, mode) as dst:
                        dst.set_pipelined(True)
                        if resume_offset > 0:
                            src.seek(resume_offset)
                        while True:
                            self._check_abort(cancel_event, pause_event)
                            chunk = src.read(chunk_size)
                            if not chunk:
                                break
                            dst.write(chunk)
                            wrote_bytes = True
                            sent += len(chunk)
                            if progress_cb:
                                progress_cb(sent, total_size)
                            if save_checkpoint and (
                                sent % (4 * 1024 * 1024) < chunk_size or sent == total_size
                            ):
                                save_checkpoint({"part_path": part_path, "offset": sent})

                    try:
                        sftp.posix_rename(part_path, clean)
                    except OSError:
                        try:
                            sftp.remove(clean)
                        except FileNotFoundError:
                            pass
                        sftp.rename(part_path, clean)
                    break
                except BaseException as exc:
                    cancelled = bool(cancel_event is not None and cancel_event.is_set())
                    paused = bool(pause_event is not None and pause_event.is_set())
                    if cancelled:
                        try:
                            sftp.remove(part_path)
                        except OSError:
                            pass
                    if isinstance(exc, (EOFError, OSError, paramiko.SSHException)):
                        self._reset_session_locked()
                        if (
                            reused
                            and attempt == 0
                            and not wrote_bytes
                            and not cancelled
                            and not paused
                        ):
                            continue
                    raise

        return UploadResult(
            remote_path=clean,
            size=total_size,
            url=f"sftp://{self.config['username']}@{self.config['host']}:{self.config.get('port', 22)}{clean}",
        )
