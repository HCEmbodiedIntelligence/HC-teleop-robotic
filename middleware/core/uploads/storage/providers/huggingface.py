"""Hugging Face Hub Dataset provider (Access Token, LFS batch upload, Commit API, hf-mirror preset)."""
from __future__ import annotations

import base64
import hashlib
import json
from pathlib import Path
import threading
from typing import Any
from urllib.parse import quote

import requests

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

LFS_THRESHOLD_BYTES = 10 * 1024 * 1024
LFS_EXTENSIONS = {".mp4", ".mkv", ".mcap", ".parquet", ".zip", ".tar", ".gz", ".bin", ".h5"}


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        while chunk := handle.read(1024 * 1024):
            digest.update(chunk)
    return digest.hexdigest()


class HuggingFaceProvider(StorageProvider):
    """Hugging Face Hub dataset storage provider tailored for LeRobot & MCAP datasets."""

    spec = ProviderSpec(
        id="huggingface",
        name="Hugging Face Hub",
        category="dataset_hub",
        description="使用 Access Token 将 LeRobot / MCAP 数据集直接上传到 Hugging Face Datasets 仓库（支持 hf-mirror 镜像）。",
        auth_mode="token",
        capabilities=ProviderCapabilities(
            multipart=True,
            resumable=False,
            browse_dirs=True,
            mkdir=False,
            quota=False,
        ),
        presets=[
            PresetSpec(
                id="hf_official",
                name="Hugging Face 官方",
                description="https://huggingface.co",
                values={"endpoint": "https://huggingface.co", "revision": "main"},
            ),
            PresetSpec(
                id="hf_mirror",
                name="HF-Mirror 国内镜像",
                description="https://hf-mirror.com",
                values={"endpoint": "https://hf-mirror.com", "revision": "main"},
            ),
        ],
        fields=[
            FieldSpec(
                name="endpoint",
                label="Hub 地址",
                type="text",
                required=True,
                default="https://huggingface.co",
                placeholder="https://huggingface.co 或 https://hf-mirror.com",
            ),
            FieldSpec(
                name="repo_id",
                label="数据集仓库 (Repo ID)",
                type="text",
                required=True,
                placeholder="username/my-robot-datasets",
                help="格式为「用户名或组织名/数据集名」，若不存在且勾选自动创建则会自动建库",
            ),
            FieldSpec(
                name="token",
                label="Access Token (Write 权限)",
                type="password",
                required=True,
                secret=True,
                placeholder="hf_...",
                help="在 Hugging Face Settings → Access Tokens 创建具有 Write 权限的令牌",
            ),
            FieldSpec(
                name="base_path",
                label="仓库内子目录前缀",
                type="text",
                default="",
                placeholder="留空传至仓库根目录，或填 x1l",
            ),
            FieldSpec(
                name="revision",
                label="分支 (Branch)",
                type="text",
                default="main",
                advanced=True,
            ),
            FieldSpec(
                name="private",
                label="新建仓库时设为私有 (Private)",
                type="boolean",
                default=True,
                advanced=True,
            ),
            FieldSpec(
                name="auto_create_repo",
                label="仓库不存在时自动创建",
                type="boolean",
                default=True,
                advanced=True,
            ),
        ],
    )

    def _endpoint(self) -> str:
        return str(self.config.get("endpoint") or "https://huggingface.co").strip().rstrip("/")

    def _headers(self) -> dict[str, str]:
        return {
            "Authorization": f"Bearer {self.config['token']}",
            "User-Agent": "hc-teleop-robotic/1.0",
        }

    def _repo_id(self) -> str:
        repo = str(self.config["repo_id"]).strip().strip("/")
        if "/" not in repo:
            raise StorageError("HF_REPO_INVALID", "Repo ID 格式必须为「用户名/仓库名」")
        return repo

    def _ensure_repo(self, session: requests.Session) -> None:
        repo_id = self._repo_id()
        resp = session.get(f"{self._endpoint()}/api/datasets/{repo_id}", timeout=20)
        if resp.status_code == 200:
            return
        if resp.status_code == 404 and self.config.get("auto_create_repo", True):
            owner, name = repo_id.split("/", 1)
            create_resp = session.post(
                f"{self._endpoint()}/api/repos/create",
                json={
                    "type": "dataset",
                    "name": name,
                    "organization": owner,
                    "private": bool(self.config.get("private", True)),
                },
                timeout=20,
            )
            if create_resp.status_code in (200, 201, 409):
                return
            # Retry without organization in case owner is the authenticated user
            create_resp2 = session.post(
                f"{self._endpoint()}/api/repos/create",
                json={
                    "type": "dataset",
                    "name": name,
                    "private": bool(self.config.get("private", True)),
                },
                timeout=20,
            )
            if create_resp2.status_code in (200, 201, 409):
                return
            raise StorageError(
                "HF_REPO_CREATE_FAILED",
                f"创建 Hugging Face 数据集仓库失败（HTTP {create_resp2.status_code}）：{create_resp2.text[:200]}",
            )
        raise StorageError(
            f"HF_HTTP_{resp.status_code}",
            f"无法访问数据集仓库 {repo_id}（HTTP {resp.status_code}）",
        )

    def test_connection(self) -> ConnectionResult:
        with requests.Session() as session:
            session.headers.update(self._headers())
            try:
                who = session.get(f"{self._endpoint()}/api/whoami-v2", timeout=20)
            except requests.RequestException as exc:
                raise StorageError(
                    "HF_NETWORK_ERROR", f"连接 Hugging Face Hub 失败：{exc}", retryable=True
                ) from exc
            if who.status_code in (401, 403):
                raise StorageError("HF_AUTH_FAILED", "Hugging Face Token 无效或缺少权限")
            if who.status_code >= 400:
                raise StorageError(f"HF_HTTP_{who.status_code}", f"校验失败（HTTP {who.status_code}）")
            info = who.json()
            user = info.get("name") or info.get("fullname") or "HF User"
            repo_id = self._repo_id()
            repo_resp = session.get(f"{self._endpoint()}/api/datasets/{repo_id}", timeout=20)
            if repo_resp.status_code == 200:
                note = f"仓库 datasets/{repo_id} 已就绪"
            elif repo_resp.status_code == 404 and self.config.get("auto_create_repo", True):
                note = f"仓库 datasets/{repo_id} 将在首次上传时自动创建"
            else:
                raise StorageError(
                    f"HF_REPO_{repo_resp.status_code}",
                    f"无法访问仓库 datasets/{repo_id}（HTTP {repo_resp.status_code}）",
                )
        return ConnectionResult(ok=True, account=f"{user} → datasets/{repo_id}", message=f"验证通过，{note}")

    def list_dir(self, remote_path: str = "/") -> list[RemoteEntry]:
        repo_id = self._repo_id()
        revision = str(self.config.get("revision") or "main")
        clean = normalize_remote_path(remote_path, leading_slash=False)
        suffix = f"/{quote(clean, safe='/')}" if clean else ""
        url = f"{self._endpoint()}/api/datasets/{repo_id}/tree/{quote(revision, safe='')}{suffix}"
        with requests.Session() as session:
            session.headers.update(self._headers())
            try:
                resp = session.get(url, timeout=25)
            except requests.RequestException as exc:
                raise StorageError("HF_NETWORK_ERROR", f"列目录失败：{exc}", retryable=True) from exc
            if resp.status_code == 404:
                return []
            if resp.status_code >= 400:
                raise StorageError(f"HF_HTTP_{resp.status_code}", f"列目录失败（HTTP {resp.status_code}）")
            items = resp.json()
        entries: list[RemoteEntry] = []
        for item in items if isinstance(items, list) else []:
            path = str(item.get("path") or "")
            if not path:
                continue
            entries.append(
                RemoteEntry(
                    name=path.rsplit("/", 1)[-1],
                    path="/" + path.lstrip("/"),
                    is_dir=item.get("type") == "directory",
                    size=int(item.get("size") or 0),
                )
            )
        entries.sort(key=lambda e: (not e.is_dir, e.name.lower()))
        return entries

    def ensure_dir(self, remote_path: str) -> None:
        # Git/HF repositories create directories implicitly on file commit.
        normalize_remote_path(remote_path, leading_slash=False)

    def _upload_lfs_object(
        self,
        session: requests.Session,
        local_path: Path,
        oid: str,
        size: int,
        *,
        progress_cb: ProgressCallback | None,
        cancel_event: threading.Event | None,
        pause_event: threading.Event | None,
    ) -> None:
        repo_id = self._repo_id()
        batch_url = f"{self._endpoint()}/datasets/{repo_id}.git/info/lfs/objects/batch"
        resp = session.post(
            batch_url,
            headers={
                "Accept": "application/vnd.git-lfs+json",
                "Content-Type": "application/vnd.git-lfs+json",
            },
            json={
                "operation": "upload",
                "transfers": ["basic", "multipart"],
                "objects": [{"oid": oid, "size": size}],
                "hash_algo": "sha256",
            },
            timeout=60,
        )
        if resp.status_code >= 400:
            raise StorageError(
                f"HF_LFS_{resp.status_code}",
                f"HF LFS 批次初始化失败（HTTP {resp.status_code}）：{resp.text[:200]}",
                retryable=resp.status_code >= 500,
            )
        data = resp.json()
        obj = (data.get("objects") or [{}])[0]
        if obj.get("error"):
            raise StorageError("HF_LFS_ERROR", str(obj["error"]))
        actions = obj.get("actions") or {}
        upload_action = actions.get("upload")
        if not upload_action:
            # Object already exists in LFS store (deduplicated)
            if progress_cb:
                progress_cb(size, size)
            return

        transfer = data.get("transfer") or "basic"
        if transfer == "multipart":
            header = upload_action.get("header") or {}
            chunk_size = int(header.get("chunk_size") or 100 * 1024 * 1024)
            completion_url = upload_action["href"]
            part_urls = sorted(
                ((int(k), v) for k, v in header.items() if k.isdigit()),
                key=lambda item: item[0],
            )
            parts_payload: list[dict[str, Any]] = []
            uploaded = 0
            with local_path.open("rb") as handle:
                for part_num, part_url in part_urls:
                    self._check_abort(cancel_event, pause_event)
                    chunk = handle.read(chunk_size)
                    put_resp = requests.put(part_url, data=chunk, timeout=600)
                    if put_resp.status_code >= 400:
                        raise StorageError(
                            f"HF_LFS_PART_{put_resp.status_code}",
                            f"HF LFS 分片 {part_num} 上传失败（HTTP {put_resp.status_code}）",
                            retryable=True,
                        )
                    parts_payload.append(
                        {"partNumber": part_num, "etag": put_resp.headers.get("ETag", "").strip('"')}
                    )
                    uploaded += len(chunk)
                    if progress_cb:
                        progress_cb(uploaded, size)
            comp = session.post(
                completion_url,
                json={"oid": oid, "parts": parts_payload},
                timeout=120,
            )
            if comp.status_code >= 400:
                raise StorageError(
                    f"HF_LFS_COMPLETE_{comp.status_code}",
                    f"HF LFS 分片合并失败（HTTP {comp.status_code}）",
                    retryable=True,
                )
        else:
            self._check_abort(cancel_event, pause_event)
            put_headers = dict(upload_action.get("header") or {})
            with local_path.open("rb") as handle:
                put_resp = requests.put(
                    upload_action["href"],
                    headers=put_headers,
                    data=handle,
                    timeout=600,
                )
            if put_resp.status_code >= 400:
                raise StorageError(
                    f"HF_LFS_PUT_{put_resp.status_code}",
                    f"HF LFS 上传失败（HTTP {put_resp.status_code}）",
                    retryable=True,
                )
            if progress_cb:
                progress_cb(size, size)

        verify_action = actions.get("verify")
        if verify_action:
            v_resp = session.post(
                verify_action["href"],
                headers=verify_action.get("header") or {},
                json={"oid": oid, "size": size},
                timeout=60,
            )
            if v_resp.status_code >= 400:
                raise StorageError(
                    f"HF_LFS_VERIFY_{v_resp.status_code}",
                    f"HF LFS 校验失败（HTTP {v_resp.status_code}）",
                    retryable=True,
                )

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
        rel = normalize_remote_path(remote_path, leading_slash=False)
        if not rel:
            raise StorageError("INVALID_REMOTE_PATH", "远端文件路径不能为空")
        size = local_path.stat().st_size
        repo_id = self._repo_id()
        revision = str(self.config.get("revision") or "main")
        use_lfs = size >= LFS_THRESHOLD_BYTES or local_path.suffix.lower() in LFS_EXTENSIONS

        with requests.Session() as session:
            session.headers.update(self._headers())
            self._ensure_repo(session)
            oid = _sha256_file(local_path)
            if use_lfs:
                self._upload_lfs_object(
                    session,
                    local_path,
                    oid,
                    size,
                    progress_cb=progress_cb,
                    cancel_event=cancel_event,
                    pause_event=pause_event,
                )
                file_op = {
                    "key": "lfsFile",
                    "value": {"path": rel, "algo": "sha256", "oid": oid, "size": size},
                }
            else:
                encoded = base64.b64encode(local_path.read_bytes()).decode("ascii")
                file_op = {
                    "key": "file",
                    "value": {"path": rel, "content": encoded, "encoding": "base64"},
                }
                if progress_cb:
                    progress_cb(size, size)

            ndjson = "\n".join(
                [
                    json.dumps(
                        {"key": "header", "value": {"summary": f"Upload {rel}"}},
                        ensure_ascii=False,
                    ),
                    json.dumps(file_op, ensure_ascii=False),
                ]
            )
            commit_url = f"{self._endpoint()}/api/datasets/{repo_id}/commit/{quote(revision, safe='')}"
            commit_resp = session.post(
                commit_url,
                headers={"Content-Type": "application/x-ndjson"},
                data=ndjson.encode("utf-8"),
                timeout=120,
            )
            if commit_resp.status_code >= 400:
                raise StorageError(
                    f"HF_COMMIT_{commit_resp.status_code}",
                    f"提交到 Hugging Face Hub 失败（HTTP {commit_resp.status_code}）：{commit_resp.text[:200]}",
                    retryable=commit_resp.status_code >= 500,
                )
        return UploadResult(
            remote_path="/" + rel,
            size=size,
            etag=oid,
            url=f"{self._endpoint()}/datasets/{repo_id}/blob/{revision}/{rel}",
        )
