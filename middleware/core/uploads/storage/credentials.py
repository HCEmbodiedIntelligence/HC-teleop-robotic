"""Local encrypted credential & target store (0600 key, atomic writes, redacted reads)."""
from __future__ import annotations

import base64
import copy
import json
import os
from pathlib import Path
import tempfile
import threading
from typing import Any

from cryptography.fernet import Fernet, InvalidToken

from .base import StorageError


ENC_PREFIX = "enc:v1:"


def atomic_write_json(path: Path, data: Any, *, mode: int = 0o600) -> None:
    """Atomically write JSON with fsync and restrictive permissions."""
    path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
    fd, tmp_name = tempfile.mkstemp(prefix=path.name + ".", dir=str(path.parent))
    try:
        os.fchmod(fd, mode)
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(data, handle, ensure_ascii=False, indent=2)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(tmp_name, path)
    finally:
        if os.path.exists(tmp_name):
            try:
                os.unlink(tmp_name)
            except OSError:
                pass


def read_json_file(path: Path, default: Any = None) -> Any:
    if not path.exists():
        return copy.deepcopy(default)
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise StorageError("STORE_CORRUPT", f"无法读取状态文件 {path.name}: {exc}") from exc


class SecretBox:
    """Fernet symmetric encryption backed by a local 0600 master key file."""

    def __init__(self, key_path: Path) -> None:
        self.key_path = Path(key_path)
        self._lock = threading.Lock()
        self._fernet = self._load_or_create()

    def _load_or_create(self) -> Fernet:
        self.key_path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        if self.key_path.exists():
            raw = self.key_path.read_bytes().strip()
            try:
                return Fernet(raw)
            except (ValueError, TypeError) as exc:
                raise StorageError("KEY_INVALID", "本地凭据密钥文件损坏") from exc
        key = Fernet.generate_key()
        fd, tmp_name = tempfile.mkstemp(prefix=".key.", dir=str(self.key_path.parent))
        try:
            os.fchmod(fd, 0o600)
            with os.fdopen(fd, "wb") as handle:
                handle.write(key)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp_name, self.key_path)
        finally:
            if os.path.exists(tmp_name):
                try:
                    os.unlink(tmp_name)
                except OSError:
                    pass
        return Fernet(key)

    def encrypt_str(self, plaintext: str) -> str:
        if not plaintext:
            return ""
        if plaintext.startswith(ENC_PREFIX):
            return plaintext
        with self._lock:
            token = self._fernet.encrypt(plaintext.encode("utf-8")).decode("ascii")
        return ENC_PREFIX + token

    def decrypt_str(self, value: str) -> str:
        if not value:
            return ""
        if not isinstance(value, str) or not value.startswith(ENC_PREFIX):
            return str(value)
        token = value[len(ENC_PREFIX) :].encode("ascii")
        try:
            with self._lock:
                return self._fernet.decrypt(token).decode("utf-8")
        except (InvalidToken, ValueError) as exc:
            raise StorageError("SECRET_DECRYPT_FAILED", "本地保存的凭据无法解密，请重新填写") from exc

    def encrypt_dict(self, payload: dict[str, Any]) -> str:
        if not payload:
            return ""
        raw = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        return self.encrypt_str(raw)

    def decrypt_dict(self, ciphertext: str) -> dict[str, Any]:
        if not ciphertext:
            return {}
        plain = self.decrypt_str(ciphertext)
        if not plain:
            return {}
        try:
            value = json.loads(plain)
            return value if isinstance(value, dict) else {}
        except json.JSONDecodeError:
            return {}


def mask_preview(value: str) -> str:
    """Return a non-recoverable masked hint for UI display."""
    if not value:
        return ""
    if len(value) <= 4:
        return "••••"
    return value[:2] + "••••" + value[-2:]


def generate_token(nbytes: int = 24) -> str:
    return base64.urlsafe_b64encode(os.urandom(nbytes)).decode("ascii").rstrip("=")
