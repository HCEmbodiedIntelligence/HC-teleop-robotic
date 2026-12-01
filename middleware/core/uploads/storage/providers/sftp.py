"""SFTP / SSH storage provider (password or private key auth, resumable .part transfers)."""
from __future__ import annotations

from datetime import datetime, timezone
import io
from pathlib import Path
import stat as stat_mod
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


def _load_private_key(key_text: str, passphrase: str | None) -> paramiko.PKey:
    text = key_text.strip()
    if text and not text.startswith("-----BEGIN"):
        candidate = Path(text).expanduser()
        if candidate.is_file():
            text = candidate.read_text(encoding="utf-8")
    errors: list[str] = []
    for key_cls in (paramiko.Ed25519Key, paramiko.RSAKey, paramiko.ECDSAKey):
        try:
            return key_cls.from_private_key(io.StringIO(text), password=passphrase or None)
        except Exception as exc:
            errors.append(str(exc))
    raise StorageError("SFTP_KEY_INVALID", f"无法解析 SSH 私钥：{errors[-1] if errors else ''}")


class SftpProvider(StorageProvider):
    """SFTP provider for uploading directly to GPU training clusters or SSH/NAS hosts."""

    spec = ProviderSpec(
        id="sftp",
        name="SFTP / SSH 服务器",
        category="protocol",
        description="通过 SSH/SFTP 直传至内网 GPU 训练服务器、工作站或 NAS，支持密码/私钥认证与断点续传。",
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
                label="SSH 私钥内容或本机路径",
                type="textarea",
                secret=True,
                default="",
                placeholder="粘贴 PEM 私钥内容，或填 ~/.ssh/id_ed25519",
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
                name="base_path",
                label="默认上传目录",
                type="text",
                required=True,
                default="/tmp/teleop_datasets",
                placeholder="/data/teleop_datasets",
            ),
        ],
    )

    def _connect(self) -> tuple[paramiko.SSHClient, paramiko.SFTPClient]:
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        host = str(self.config["host"]).strip()
        port = int(self.config.get("port") or 22)
        username = str(self.config["username"]).strip()
        password = str(self.config.get("password") or "")
        key_text = str(self.config.get("private_key") or "")
        passphrase = str(self.config.get("key_passphrase") or "")
        pkey = _load_private_key(key_text, passphrase) if key_text else None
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
                look_for_keys=bool(not password and pkey is None),
                allow_agent=bool(not password and pkey is None),
            )
            sftp = client.open_sftp()
            return client, sftp
        except paramiko.AuthenticationException as exc:
            client.close()
            raise StorageError("SFTP_AUTH_FAILED", f"SFTP 认证失败：{exc}") from exc
        except Exception as exc:
            client.close()
            raise StorageError(
                "SFTP_CONNECT_FAILED", f"连接 SFTP 服务器失败：{exc}", retryable=True
            ) from exc

    def _resolve_path(self, sftp: paramiko.SFTPClient, remote_path: str) -> str:
        clean = normalize_remote_path(remote_path, leading_slash=True)
        return clean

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

    def test_connection(self) -> ConnectionResult:
        client, sftp = self._connect()
        try:
            base_path = normalize_remote_path(
                str(self.config.get("base_path") or "/"), leading_slash=True
            )
            try:
                sftp.stat(base_path)
                suffix = f"目录 {base_path} 可访问"
            except FileNotFoundError:
                suffix = f"目录 {base_path} 尚未创建（上传时自动建立）"
        finally:
            sftp.close()
            client.close()
        return ConnectionResult(
            ok=True,
            account=f"{self.config['username']}@{self.config['host']}:{self.config.get('port', 22)}",
            message=f"SFTP 连接成功，{suffix}",
        )

    def list_dir(self, remote_path: str = "/") -> list[RemoteEntry]:
        client, sftp = self._connect()
        try:
            clean = self._resolve_path(sftp, remote_path)
            try:
                attrs = sftp.listdir_attr(clean)
            except FileNotFoundError:
                return []
            entries: list[RemoteEntry] = []
            for item in attrs:
                is_dir = stat_mod.S_ISDIR(item.st_mode or 0)
                full = f"{clean.rstrip('/')}/{item.filename}" if clean != "/" else f"/{item.filename}"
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
        finally:
            sftp.close()
            client.close()

    def ensure_dir(self, remote_path: str) -> None:
        client, sftp = self._connect()
        try:
            self._ensure_dir_with_sftp(sftp, remote_path)
        finally:
            sftp.close()
            client.close()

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

        client, sftp = self._connect()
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
                    sent += len(chunk)
                    if progress_cb:
                        progress_cb(sent, total_size)
                    if save_checkpoint and (sent % (4 * 1024 * 1024) < chunk_size or sent == total_size):
                        save_checkpoint({"part_path": part_path, "offset": sent})

            try:
                sftp.posix_rename(part_path, clean)
            except OSError:
                try:
                    sftp.remove(clean)
                except FileNotFoundError:
                    pass
                sftp.rename(part_path, clean)
        except BaseException:
            if cancel_event is not None and cancel_event.is_set():
                try:
                    sftp.remove(part_path)
                except OSError:
                    pass
            raise
        finally:
            sftp.close()
            client.close()

        return UploadResult(
            remote_path=clean,
            size=total_size,
            url=f"sftp://{self.config['username']}@{self.config['host']}:{self.config.get('port', 22)}{clean}",
        )
