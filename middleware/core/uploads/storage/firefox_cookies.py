"""Safe, explicit user-initiated local browser & CLI credential importer for cloud drives.

- Supports Ubuntu Snap, Flatpak, traditional ~/.mozilla/firefox, and XDG ~/.config/mozilla/firefox profiles.
- Baidu Netdisk: merges persistent cookies (cookies.sqlite + -wal) and session cookies (recovery.jsonlz4).
- Aliyun Drive: reads Firefox LocalStorage (storage/default/https+++www.alipan.com/ls/data.sqlite, including
  Snappy-compressed values) for `token` JSON (refresh_token / access_token / drive_id / device_id).
- OneDrive: reads Firefox LocalStorage (unencrypted MSAL tokens) and optional local ~/.config/rclone/rclone.conf.
- Hugging Face Hub: reads local huggingface-cli cache (~/.cache/huggingface/token) or HF_TOKEN env.
- Never returns raw secrets to browsers; only invoked on explicit local user click.
"""
from __future__ import annotations

import configparser
import json
import os
from pathlib import Path
import shutil
import sqlite3
import struct
import tempfile
import time
from typing import Any, Iterable

from .base import StorageError
from .providers.baidu_pan import normalize_baidu_cookie

MOZLZ4_MAGIC = b"mozLz40\x00"
MAX_MOZLZ4_OUTPUT_BYTES = 128 * 1024 * 1024
MAX_SNAPPY_OUTPUT_BYTES = 64 * 1024 * 1024

BAIDU_ALLOWED_HOSTS: tuple[str, ...] = (
    "baidu.com",
    ".baidu.com",
    "pan.baidu.com",
    ".pan.baidu.com",
    "yun.baidu.com",
    ".yun.baidu.com",
)

BAIDU_SESSION_COOKIES: frozenset[str] = frozenset(
    {
        "BDUSS",
        "BDUSS_BFESS",
        "STOKEN",
        "BAIDUID",
        "BAIDUID_BFESS",
        "PANPSC",
        "PANWEB",
        "csrfToken",
        "ndut_fmt",
        "SBOX_ID",
        "PSTM",
        "BIDUPSID",
    }
)


def default_firefox_roots(home: Path | None = None) -> list[Path]:
    """Return standard Linux Firefox profile parent directories."""
    base = Path(home) if home is not None else Path.home()
    return [
        base / "snap" / "firefox" / "common" / ".mozilla" / "firefox",
        base / "snap" / "firefox" / "common" / ".config" / "mozilla" / "firefox",
        base / ".mozilla" / "firefox",
        base / ".config" / "mozilla" / "firefox",
        base / ".var" / "app" / "org.mozilla.firefox" / ".mozilla" / "firefox",
        base / ".var" / "app" / "org.mozilla.firefox" / ".config" / "mozilla" / "firefox",
    ]


def decompress_mozlz4(data: bytes) -> bytes:
    """Decompress Mozilla mozLz40 (.jsonlz4 / .baklz4) payloads without requiring third-party lz4."""
    if len(data) < 12 or data[:8] != MOZLZ4_MAGIC:
        raise ValueError("invalid mozLz40 header")
    uncompressed_size = struct.unpack("<I", data[8:12])[0]
    if uncompressed_size > MAX_MOZLZ4_OUTPUT_BYTES:
        raise ValueError("mozLz40 payload exceeds size limit")

    payload = data[12:]
    try:
        import lz4.block  # type: ignore[import-not-found]

        return lz4.block.decompress(payload, uncompressed_size=uncompressed_size)
    except Exception:
        pass

    out = bytearray()
    i = 0
    n = len(payload)
    while i < n:
        token = payload[i]
        i += 1
        lit_len = token >> 4
        if lit_len == 15:
            while i < n:
                extra = payload[i]
                i += 1
                lit_len += extra
                if extra != 255:
                    break
        if i + lit_len > n:
            raise ValueError("truncated mozLz40 literal block")
        out.extend(payload[i : i + lit_len])
        i += lit_len
        if i >= n:
            break
        if i + 2 > n:
            raise ValueError("truncated mozLz40 match offset")
        offset = payload[i] | (payload[i + 1] << 8)
        i += 2
        if offset <= 0 or offset > len(out):
            raise ValueError("invalid mozLz40 match offset")
        match_len = (token & 0x0F) + 4
        if (token & 0x0F) == 15:
            while i < n:
                extra = payload[i]
                i += 1
                match_len += extra
                if extra != 255:
                    break
        if len(out) + match_len > MAX_MOZLZ4_OUTPUT_BYTES:
            raise ValueError("mozLz40 output exceeds size limit")
        start = len(out) - offset
        if offset >= match_len:
            out.extend(out[start : start + match_len])
        else:
            for j in range(match_len):
                out.append(out[start + j])
    if len(out) != uncompressed_size:
        raise ValueError(f"mozLz40 size mismatch: expected {uncompressed_size}, got {len(out)}")
    return bytes(out)


def _profile_freshness(profile_dir: Path) -> float:
    best = 0.0
    for rel in (
        "cookies.sqlite-wal",
        "cookies.sqlite",
        "sessionstore-backups/recovery.jsonlz4",
        "sessionstore.jsonlz4",
    ):
        candidate = profile_dir / rel
        if candidate.is_file():
            try:
                best = max(best, candidate.stat().st_mtime)
            except OSError:
                pass
    return best


def discover_firefox_profiles(roots: Iterable[Path] | None = None) -> list[Path]:
    """Discover Firefox profile directories containing cookies or sessionstore files, newest first."""
    search_roots = list(roots) if roots is not None else default_firefox_roots()
    profiles: list[Path] = []
    seen: set[Path] = set()
    for root in search_roots:
        if not root.is_dir():
            continue
        try:
            children = list(root.iterdir())
        except OSError:
            continue
        for child in children:
            if not child.is_dir():
                continue
            has_store = (
                (child / "cookies.sqlite").is_file()
                or (child / "sessionstore-backups" / "recovery.jsonlz4").is_file()
                or (child / "sessionstore.jsonlz4").is_file()
            )
            if not has_store:
                continue
            resolved = child.resolve()
            if resolved in seen:
                continue
            seen.add(resolved)
            profiles.append(child)
    profiles.sort(key=_profile_freshness, reverse=True)
    return profiles


def _origin_rank_str(origin_attrs: str) -> int:
    text = str(origin_attrs or "").strip()
    if not text:
        return 0
    if "privateBrowsingId=" in text and "privateBrowsingId=0" not in text:
        return 3
    if "partitionKey=" in text or "firstPartyDomain=" in text:
        return 2
    return 1


def _origin_rank_obj(origin_attrs: Any) -> int:
    if isinstance(origin_attrs, str):
        return _origin_rank_str(origin_attrs)
    if not isinstance(origin_attrs, dict):
        return 0
    if origin_attrs.get("privateBrowsingId"):
        return 3
    if origin_attrs.get("partitionKey") or origin_attrs.get("firstPartyDomain"):
        return 2
    if origin_attrs.get("userContextId"):
        return 1
    return 0


def _is_expired(expiry: Any, now_sec: int) -> bool:
    if not expiry:
        return False
    try:
        exp_val = int(expiry)
    except (TypeError, ValueError):
        return False
    if exp_val <= 0:
        return False
    if exp_val > 10_000_000_000:
        exp_val //= 1000
    return exp_val <= now_sec


def _read_sqlite_baidu_cookies(
    profile_dir: Path, now_sec: int
) -> tuple[float, list[tuple[int, int, str, str]]]:
    """Copy cookies.sqlite (+wal) to a private temp dir and read valid persistent .baidu.com cookies."""
    cookies_db = profile_dir / "cookies.sqlite"
    if not cookies_db.is_file():
        return 0.0, []

    mtime = 0.0
    for name in ("cookies.sqlite-wal", "cookies.sqlite"):
        p = profile_dir / name
        if p.is_file():
            try:
                mtime = max(mtime, p.stat().st_mtime)
            except OSError:
                pass

    with tempfile.TemporaryDirectory(prefix="hc_ff_cookie_") as tmp:
        tmp_dir = Path(tmp)
        tmp_db = tmp_dir / "cookies.sqlite"
        shutil.copy2(cookies_db, tmp_db)
        # Copy WAL sidecar without -shm so SQLite cleanly reconstructs the index from the WAL snapshot
        wal_sidecar = profile_dir / "cookies.sqlite-wal"
        if wal_sidecar.is_file():
            try:
                shutil.copy2(wal_sidecar, tmp_dir / "cookies.sqlite-wal")
            except OSError:
                pass

        conn = sqlite3.connect(str(tmp_db), timeout=5.0)
        try:
            cur = conn.cursor()
            placeholders = ",".join("?" for _ in BAIDU_ALLOWED_HOSTS)
            cols = {row[1] for row in cur.execute("PRAGMA table_info(moz_cookies)").fetchall()}
            has_oa = "originAttributes" in cols
            select_oa = "originAttributes" if has_oa else "''"
            order_prefix = "CASE WHEN originAttributes = '' THEN 0 ELSE 1 END, " if has_oa else ""
            order_access = "lastAccessed DESC, " if "lastAccessed" in cols else ""
            sql = (
                f"SELECT host, name, value, expiry, {select_oa} FROM moz_cookies "
                f"WHERE host IN ({placeholders}) "
                f"ORDER BY {order_prefix}{order_access}expiry DESC"
            )
            rows = cur.execute(sql, BAIDU_ALLOWED_HOSTS).fetchall()
        finally:
            conn.close()

    results: list[tuple[int, int, str, str]] = []
    for host, name, value, expiry, origin_attrs in rows:
        key = str(name or "").strip()
        val = str(value or "").strip()
        if not key or not val or key not in BAIDU_SESSION_COOKIES:
            continue
        if _is_expired(expiry, now_sec):
            continue
        origin_rank = _origin_rank_str(origin_attrs)
        host_rank = 0 if "pan.baidu.com" in str(host or "") else 1
        results.append((origin_rank, host_rank, key, val))
    return mtime, results


def _read_sessionstore_baidu_cookies(
    profile_dir: Path, now_sec: int
) -> tuple[float, list[tuple[int, int, str, str]]]:
    """Read live session cookies (e.g. non-persistent BDUSS) from Firefox recovery/sessionstore .jsonlz4."""
    candidates: list[tuple[float, Path]] = []
    for rel in (
        "sessionstore-backups/recovery.jsonlz4",
        "sessionstore.jsonlz4",
        "sessionstore-backups/recovery.baklz4",
    ):
        path = profile_dir / rel
        if path.is_file():
            try:
                candidates.append((path.stat().st_mtime, path))
            except OSError:
                pass
    candidates.sort(key=lambda item: item[0], reverse=True)

    allowed_set = set(BAIDU_ALLOWED_HOSTS)
    for mtime, path in candidates:
        try:
            raw_json = decompress_mozlz4(path.read_bytes())
            data = json.loads(raw_json.decode("utf-8"))
        except (OSError, ValueError, UnicodeDecodeError):
            continue
        cookies = data.get("cookies") if isinstance(data, dict) else None
        if not isinstance(cookies, list):
            continue
        results: list[tuple[int, int, str, str]] = []
        for entry in cookies:
            if not isinstance(entry, dict):
                continue
            host = str(entry.get("host") or "").strip().lower()
            if host not in allowed_set:
                continue
            key = str(entry.get("name") or "").strip()
            val = str(entry.get("value") or "").strip()
            if not key or not val or key not in BAIDU_SESSION_COOKIES:
                continue
            if _is_expired(entry.get("expiry"), now_sec):
                continue
            origin_rank = _origin_rank_obj(entry.get("originAttributes"))
            host_rank = 0 if "pan.baidu.com" in host else 1
            results.append((origin_rank, host_rank, key, val))
        return mtime, results
    return 0.0, []


def _read_baidu_cookies_from_profile(profile_dir: Path) -> tuple[str, str]:
    """Merge persistent (cookies.sqlite) and session (recovery.jsonlz4) .baidu.com cookies."""
    now_sec = int(time.time())
    sqlite_mtime = 0.0
    sqlite_rows: list[tuple[int, int, str, str]] = []
    try:
        sqlite_mtime, sqlite_rows = _read_sqlite_baidu_cookies(profile_dir, now_sec)
    except (OSError, sqlite3.Error):
        pass

    session_mtime, session_rows = _read_sessionstore_baidu_cookies(profile_dir, now_sec)

    # Prefer the fresher store when the same cookie name appears in both persistent and session stores
    session_source_rank = 0 if session_mtime >= sqlite_mtime else 1
    sqlite_source_rank = 1 - session_source_rank

    selected: dict[str, tuple[tuple[int, int, int], str]] = {}

    def _consider(rows: list[tuple[int, int, str, str]], source_rank: int) -> None:
        for origin_rank, host_rank, key, val in rows:
            if origin_rank >= 3:
                continue
            # For STOKEN, prefer pan.baidu.com domain over generic .baidu.com; otherwise prefer fresher source
            rank = (origin_rank, host_rank, source_rank) if key == "STOKEN" else (origin_rank, source_rank, host_rank)
            existing = selected.get(key)
            if existing is None or rank < existing[0]:
                selected[key] = (rank, val)

    _consider(sqlite_rows, sqlite_source_rank)
    _consider(session_rows, session_source_rank)

    if "BDUSS" not in selected and "BDUSS_BFESS" in selected:
        selected["BDUSS"] = selected["BDUSS_BFESS"]
    if "BDUSS" not in selected:
        return "", ""

    raw_header = "; ".join(f"{k}={v}" for k, (_rank, v) in selected.items())
    return normalize_baidu_cookie(raw_header)


def read_local_firefox_baidu_cookies(
    *, roots: Iterable[Path] | None = None
) -> list[tuple[str, str, str]]:
    """Return [(profile_name, cookie_header, bduss), ...] for local Firefox profiles with Baidu BDUSS."""
    profiles = discover_firefox_profiles(roots=roots)
    if not profiles:
        raise StorageError(
            "FIREFOX_NOT_FOUND",
            "未在本机找到 Firefox 配置文件（cookies.sqlite / recovery.jsonlz4）。请确认本机已安装并在 Firefox 中打开过网页，或改用手动粘贴 BDUSS。",
            status=404,
        )
    found: list[tuple[str, str, str]] = []
    for profile in profiles:
        try:
            cookie_hdr, bduss = _read_baidu_cookies_from_profile(profile)
        except (OSError, sqlite3.Error, ValueError):
            continue
        if cookie_hdr and bduss:
            found.append((profile.name, cookie_hdr, bduss))
    if not found:
        raise StorageError(
            "FIREFOX_BAIDU_COOKIE_NOT_FOUND",
            "未在本机 Firefox 中检测到百度网盘登录态（BDUSS）。若刚刚完成扫码登录，请刷新一下百度网盘页面或等待 10～15 秒待 Firefox 写入会话后再点击「从本机 Firefox 读取登录态」。",
            status=400,
        )
    return found


def decompress_snappy(data: bytes) -> bytes:
    """Pure-Python Snappy raw block decompressor (for Firefox LocalStorage compression_type=1)."""
    if not data:
        return b""
    try:
        import snappy  # type: ignore[import-not-found]

        return snappy.uncompress(data)
    except Exception:
        pass

    # Decode varint uncompressed length
    i = 0
    n = len(data)
    uncompressed_len = 0
    shift = 0
    while i < n:
        b = data[i]
        i += 1
        uncompressed_len |= (b & 0x7F) << shift
        if not (b & 0x80):
            break
        shift += 7
        if shift > 35:
            raise ValueError("invalid snappy varint")
    if uncompressed_len > MAX_SNAPPY_OUTPUT_BYTES:
        raise ValueError("snappy payload exceeds size limit")

    out = bytearray()
    while i < n:
        tag = data[i]
        i += 1
        tag_type = tag & 0x03
        if tag_type == 0:
            # Literal
            length_code = tag >> 2
            if length_code < 60:
                lit_len = length_code + 1
            else:
                extra_bytes = length_code - 59
                if i + extra_bytes > n:
                    raise ValueError("truncated snappy literal length")
                lit_len = int.from_bytes(data[i : i + extra_bytes], "little") + 1
                i += extra_bytes
            if i + lit_len > n:
                raise ValueError("truncated snappy literal")
            out.extend(data[i : i + lit_len])
            i += lit_len
        else:
            if tag_type == 1:
                if i >= n:
                    raise ValueError("truncated snappy copy1")
                copy_len = ((tag >> 2) & 0x07) + 4
                offset = ((tag & 0xE0) << 3) | data[i]
                i += 1
            elif tag_type == 2:
                if i + 2 > n:
                    raise ValueError("truncated snappy copy2")
                copy_len = (tag >> 2) + 1
                offset = int.from_bytes(data[i : i + 2], "little")
                i += 2
            else:
                if i + 4 > n:
                    raise ValueError("truncated snappy copy4")
                copy_len = (tag >> 2) + 1
                offset = int.from_bytes(data[i : i + 4], "little")
                i += 4
            if offset <= 0 or offset > len(out):
                raise ValueError("invalid snappy copy offset")
            if len(out) + copy_len > MAX_SNAPPY_OUTPUT_BYTES:
                raise ValueError("snappy output exceeds size limit")
            start = len(out) - offset
            if offset >= copy_len:
                out.extend(out[start : start + copy_len])
            else:
                for j in range(copy_len):
                    out.append(out[start + j])
    if len(out) != uncompressed_len:
        raise ValueError(f"snappy length mismatch: expected {uncompressed_len}, got {len(out)}")
    return bytes(out)


def _decode_ls_value(blob: Any, compression_type: int, conversion_type: int) -> str:
    if isinstance(blob, str):
        return blob
    if not isinstance(blob, (bytes, bytearray, memoryview)):
        return ""
    raw = bytes(blob)
    if compression_type == 1:
        raw = decompress_snappy(raw)
    if conversion_type == 0:
        # Firefox stores eUTF16 as host-endian UTF-16 (UTF-16-LE on x86_64/arm64 Linux)
        try:
            return raw.decode("utf-16-le")
        except UnicodeDecodeError:
            return raw.decode("utf-16-be", errors="replace")
    return raw.decode("utf-8", errors="replace")


def read_firefox_localstorage(
    profile_dir: Path, origin_matches: Iterable[str]
) -> list[tuple[str, dict[str, str]]]:
    """Read key-value pairs from matching Firefox storage/default/<origin>/ls/data.sqlite databases."""
    storage_default = profile_dir / "storage" / "default"
    if not storage_default.is_dir():
        return []

    patterns = tuple(p.lower() for p in origin_matches)
    matched_dirs: list[tuple[int, float, Path]] = []
    try:
        children = list(storage_default.iterdir())
    except OSError:
        return []

    for child in children:
        if not child.is_dir():
            continue
        cname = child.name.lower()
        base_origin = cname.split("^", 1)[0]
        if not any(base_origin == pat or base_origin.endswith(pat) for pat in patterns):
            continue
        db_file = child / "ls" / "data.sqlite"
        if not db_file.is_file():
            continue
        origin_rank = 1 if "^" in cname else 0
        mtime = 0.0
        for name in ("data.sqlite-wal", "data.sqlite"):
            p = child / "ls" / name
            if p.is_file():
                try:
                    mtime = max(mtime, p.stat().st_mtime)
                except OSError:
                    pass
        matched_dirs.append((origin_rank, -mtime, child))

    matched_dirs.sort(key=lambda item: (item[0], item[1]))
    results: list[tuple[str, dict[str, str]]] = []
    for _rank, _neg_mtime, origin_dir in matched_dirs:
        db_file = origin_dir / "ls" / "data.sqlite"
        wal_file = origin_dir / "ls" / "data.sqlite-wal"
        with tempfile.TemporaryDirectory(prefix="hc_ff_ls_") as tmp:
            tmp_db = Path(tmp) / "data.sqlite"
            try:
                shutil.copy2(db_file, tmp_db)
                if wal_file.is_file():
                    shutil.copy2(wal_file, Path(tmp) / "data.sqlite-wal")
            except OSError:
                continue
            try:
                conn = sqlite3.connect(str(tmp_db), timeout=5.0)
                try:
                    cur = conn.cursor()
                    cols = {r[1] for r in cur.execute("PRAGMA table_info(data)").fetchall()}
                    has_comp = "compression_type" in cols
                    has_conv = "conversion_type" in cols
                    sel_comp = "compression_type" if has_comp else "0"
                    sel_conv = "conversion_type" if has_conv else "1"
                    rows = cur.execute(
                        f"SELECT key, value, {sel_comp}, {sel_conv} FROM data"
                    ).fetchall()
                finally:
                    conn.close()
            except sqlite3.Error:
                continue

        kv: dict[str, str] = {}
        for key, value, comp_type, conv_type in rows:
            k = str(key or "").strip()
            if not k:
                continue
            try:
                kv[k] = _decode_ls_value(value, int(comp_type or 0), int(conv_type or 1))
            except Exception:
                continue
        if kv:
            results.append((origin_dir.name, kv))
    return results


def read_local_firefox_alipan_tokens(
    *, roots: Iterable[Path] | None = None
) -> list[tuple[str, dict[str, str]]]:
    """Read Aliyun Drive (alipan.com / aliyundrive.com) web tokens from local Firefox LocalStorage."""
    profiles = discover_firefox_profiles(roots=roots)
    if not profiles:
        raise StorageError(
            "FIREFOX_NOT_FOUND",
            "未在本机找到 Firefox 配置文件。请改用「弹窗内扫码登录」（无需 AppKey）或手动粘贴 Refresh Token。",
            status=404,
        )

    alipan_origins = (
        "https+++www.alipan.com",
        "https+++alipan.com",
        "https+++www.aliyundrive.com",
        "https+++aliyundrive.com",
    )
    found: list[tuple[str, dict[str, str]]] = []
    for profile in profiles:
        ls_stores = read_firefox_localstorage(profile, alipan_origins)
        for _origin, kv in ls_stores:
            raw_tok = kv.get("token") or ""
            if not raw_tok:
                continue
            try:
                parsed = json.loads(raw_tok)
            except json.JSONDecodeError:
                continue
            if not isinstance(parsed, dict):
                continue
            refresh_token = str(parsed.get("refresh_token") or "").strip()
            access_token = str(parsed.get("access_token") or "").strip()
            if not (refresh_token or access_token):
                continue
            device_id = str(
                parsed.get("device_id")
                or kv.get("user_device_id")
                or kv.get("device_id")
                or ""
            ).strip().strip('"')
            found.append(
                (
                    profile.name,
                    {
                        "refresh_token": refresh_token,
                        "access_token": access_token,
                        "default_drive_id": str(parsed.get("default_drive_id") or "").strip(),
                        "resource_drive_id": str(parsed.get("resource_drive_id") or "").strip(),
                        "user_id": str(parsed.get("user_id") or "").strip(),
                        "nick_name": str(parsed.get("nick_name") or parsed.get("user_name") or "").strip(),
                        "device_id": device_id,
                    },
                )
            )
    if not found:
        raise StorageError(
            "FIREFOX_ALIPAN_TOKEN_NOT_FOUND",
            "未在本机 Firefox 中检测到阿里云盘登录态。可直接点击「弹窗内扫码登录」（无需打开浏览器、无需 AppKey），或先在 Firefox 登录 www.alipan.com 刷新后再重试。",
            status=400,
        )
    return found


def read_local_onedrive_tokens(
    *, roots: Iterable[Path] | None = None, rclone_conf: Path | None = None
) -> list[tuple[str, dict[str, Any]]]:
    """Read OneDrive tokens from local Firefox LocalStorage (Identity.OAuth / MSAL) or rclone.conf."""
    found: list[tuple[str, dict[str, Any]]] = []
    seen_secrets: set[str] = set()
    now_sec = int(time.time())

    # 1. Check local Firefox LocalStorage (OneDrive Web Identity.OAuth tokens & unencrypted MSAL tokens)
    onedrive_origins = (
        "https+++onedrive.live.com",
        "https+++developer.microsoft.com",
        "https+++my.microsoftpersonalcontent.com",
        ".sharepoint.com",
    )
    for profile in discover_firefox_profiles(roots=roots):
        for origin_name, kv in read_firefox_localstorage(profile, onedrive_origins):
            # 1a. OneDrive Web Identity.OAuth.*|https://api.onedrive.com|| -> {"expiration": ms, "value": "..."}
            web_candidates: list[tuple[int, int, str, int]] = []
            for k, v in kv.items():
                if not k.startswith("Identity.OAuth.") or not v or not v.lstrip().startswith("{"):
                    continue
                kl = k.lower()
                if "https://api.onedrive.com" in kl:
                    prio = 0
                elif "onedrive.live.com" in kl and "sharepoint_selfissued" not in kl:
                    prio = 1
                else:
                    continue
                try:
                    obj = json.loads(v)
                except json.JSONDecodeError:
                    continue
                if not isinstance(obj, dict):
                    continue
                val = str(obj.get("value") or "").strip()
                exp_raw = obj.get("expiration")
                if not val or _is_expired(exp_raw, now_sec):
                    continue
                exp_sec = 0
                try:
                    exp_num = int(exp_raw or 0)
                    exp_sec = exp_num // 1000 if exp_num > 10_000_000_000 else exp_num
                except (TypeError, ValueError):
                    exp_sec = 0
                web_candidates.append((prio, -exp_sec, val, exp_sec))

            web_candidates.sort(key=lambda item: (item[0], item[1]))
            for _prio, _neg_exp, val, exp_sec in web_candidates:
                if val in seen_secrets:
                    continue
                seen_secrets.add(val)
                found.append(
                    (
                        f"Firefox ({profile.name} / OneDrive Web)",
                        {
                            "access_token": val,
                            "refresh_token": "",
                            "client_id": "",
                            "expires_at": exp_sec,
                            "api_base": "https://onedrive.live.com/_api/v2.0",
                            "drive_prefix": "/drive",
                        },
                    )
                )

            # 1b. Unencrypted MSAL AccessToken / RefreshToken targeting Microsoft Graph
            access_token = ""
            refresh_token = ""
            client_id = ""
            for k, v in kv.items():
                if not v or not v.lstrip().startswith("{"):
                    continue
                kl = k.lower()
                if "accesstoken" not in kl and "refreshtoken" not in kl and "token" not in kl:
                    continue
                try:
                    obj = json.loads(v)
                except json.JSONDecodeError:
                    continue
                if not isinstance(obj, dict):
                    continue
                cred_type = str(obj.get("credentialType") or "").lower()
                secret = str(obj.get("secret") or obj.get("access_token") or "").strip()
                target = str(obj.get("target") or "").lower()
                if not secret:
                    continue
                if cred_type == "accesstoken" or ("accesstoken" in kl and secret.count(".") == 2):
                    if not target or "graph.microsoft.com" in target or "files.readwrite" in target:
                        access_token = secret
                        client_id = client_id or str(obj.get("clientId") or "").strip()
                elif cred_type == "refreshtoken":
                    refresh_token = secret
                    client_id = client_id or str(obj.get("clientId") or "").strip()
            if (access_token or refresh_token) and (access_token or refresh_token) not in seen_secrets:
                seen_secrets.add(access_token or refresh_token)
                found.append(
                    (
                        f"Firefox ({profile.name} / {origin_name})",
                        {
                            "access_token": access_token,
                            "refresh_token": refresh_token,
                            "client_id": client_id,
                        },
                    )
                )

    # 2. Also check local rclone.conf (~/.config/rclone/rclone.conf) for an existing OneDrive remote
    conf_path = rclone_conf or (Path.home() / ".config" / "rclone" / "rclone.conf")
    if conf_path.is_file():
        parser = configparser.ConfigParser(interpolation=None)
        try:
            parser.read(conf_path, encoding="utf-8")
        except (OSError, configparser.Error):
            parser = configparser.ConfigParser(interpolation=None)
        for section in parser.sections():
            if parser.get(section, "type", fallback="").strip().lower() != "onedrive":
                continue
            raw_tok = parser.get(section, "token", fallback="").strip()
            if not raw_tok:
                continue
            try:
                tok_obj = json.loads(raw_tok)
            except json.JSONDecodeError:
                continue
            if not isinstance(tok_obj, dict):
                continue
            acc = str(tok_obj.get("access_token") or "").strip()
            ref = str(tok_obj.get("refresh_token") or "").strip()
            if acc or ref:
                found.append(
                    (
                        f"rclone ({section})",
                        {
                            "access_token": acc,
                            "refresh_token": ref,
                            "client_id": parser.get(section, "client_id", fallback="").strip(),
                            "client_secret": parser.get(section, "client_secret", fallback="").strip(),
                        },
                    )
                )

    if not found:
        raise StorageError(
            "ONEDRIVE_LOCAL_TOKEN_NOT_FOUND",
            "未在本机 Firefox 或 rclone 中检测到可直接使用的 OneDrive 令牌（OneDrive 网页版会加密本地缓存）。请直接点击「设备码登录（免注册应用）」，在弹出的微软登录页输入设备码即可自动获取并长期续期。",
            status=400,
        )
    return found


def read_local_huggingface_token(*, home: Path | None = None) -> tuple[str, str]:
    """Read local Hugging Face Hub access token from env or huggingface-cli cache."""
    for env_key in ("HF_TOKEN", "HUGGING_FACE_HUB_TOKEN"):
        val = os.environ.get(env_key, "").strip()
        if val:
            return f"环境变量 {env_key}", val

    base = Path(home) if home is not None else Path.home()
    candidates: list[Path] = []
    hf_home = os.environ.get("HF_HOME", "").strip()
    if hf_home:
        candidates.append(Path(hf_home) / "token")
    candidates.extend(
        [
            base / ".cache" / "huggingface" / "token",
            base / ".huggingface" / "token",
        ]
    )
    for path in candidates:
        if path.is_file():
            try:
                tok = path.read_text(encoding="utf-8").strip()
            except OSError:
                continue
            if tok:
                return str(path), tok

    raise StorageError(
        "HF_LOCAL_TOKEN_NOT_FOUND",
        "未在本机找到 Hugging Face 令牌（~/.cache/huggingface/token 或 HF_TOKEN）。请点「打开令牌页」复制 hf_... 令牌粘贴保存，或在终端运行 huggingface-cli login 后重试。",
        status=400,
    )
