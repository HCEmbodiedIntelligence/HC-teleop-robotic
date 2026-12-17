from __future__ import annotations

import json
from pathlib import Path
from typing import Any


_PRIMITIVE_TYPES = {
    "bool", "byte", "char", "float32", "float64",
    "int8", "uint8", "int16", "uint16", "int32", "uint32", "int64", "uint64",
    "string", "wstring",
}

RECORDING_METADATA_NAME = "hc_teleop.session"
PUBLISHED_WIRE_METADATA = "hc_teleop.published_action/v1"


def _ordinary_capture(metadata: dict[str, Any]) -> bool:
    return not any(
        metadata.get(key)
        for key in ("capture_mode", "capture_snapshot", "capture_snapshots")
    )


def _get_msg_def(msg_type: str) -> bytes:
    """Recursively resolve ROS 2 message definition and all nested type definitions."""
    try:
        import re
        import ament_index_python

        parts = msg_type.strip().split("/")
        if len(parts) == 3 and parts[1] == "msg":
            top_pkg, _, top_name = parts
        elif len(parts) == 2:
            top_pkg, top_name = parts
        else:
            return b""

        visited = set()

        def get_file(pkg: str, name: str) -> tuple[str, str] | None:
            try:
                share_dir = Path(ament_index_python.get_package_share_directory(pkg))
                msg_file = share_dir / "msg" / f"{name}.msg"
                if msg_file.is_file():
                    return f"{pkg}/msg/{name}", msg_file.read_text(encoding="utf-8")
            except Exception:
                pass
            return None

        def find_dependencies(text: str, current_pkg: str) -> list[tuple[str, str]]:
            deps = []
            for line in text.splitlines():
                line = line.split("#")[0].strip()
                if not line or "=" in line:
                    continue
                field_type = line.split()[0]
                base_type = re.sub(r"\[.*?\]", "", field_type)
                if (
                    base_type in _PRIMITIVE_TYPES
                    or base_type.startswith("string<")
                    or base_type.startswith("wstring<")
                ):
                    continue
                type_parts = base_type.split("/")
                if len(type_parts) == 3 and type_parts[1] == "msg":
                    dep_pkg, dep_name = type_parts[0], type_parts[2]
                elif len(type_parts) == 2:
                    dep_pkg, dep_name = type_parts[0], type_parts[1]
                elif len(type_parts) == 1:
                    dep_pkg, dep_name = current_pkg, type_parts[0]
                else:
                    continue
                deps.append((dep_pkg, dep_name))
            return deps

        top_res = get_file(top_pkg, top_name)
        if not top_res:
            return b""
        _, top_text = top_res
        visited.add((top_pkg, top_name))

        dep_queue = find_dependencies(top_text, top_pkg)
        sub_defs = []

        while dep_queue:
            dep_pkg, dep_name = dep_queue.pop(0)
            key = (dep_pkg, dep_name)
            if key in visited:
                continue
            visited.add(key)
            res = get_file(dep_pkg, dep_name)
            if not res:
                continue
            _, text = res
            sub_defs.append((dep_pkg, dep_name, text))
            dep_queue.extend(find_dependencies(text, dep_pkg))

        out = [top_text.rstrip()]
        sep = "=" * 80
        for dep_pkg, dep_name, text in sub_defs:
            out.append(f"\n{sep}\nMSG: {dep_pkg}/{dep_name}\n{text.rstrip()}")

        return "\n".join(out).encode("utf-8")
    except Exception:
        return b""


def read_recording_metadata(path: Path) -> dict[str, str]:
    """Read HC Teleop session metadata; legacy/external MCAP files return {}."""
    try:
        from mcap.reader import make_reader

        with path.open("rb") as stream:
            reader = make_reader(stream)
            for record in reader.iter_metadata():
                if record.name == RECORDING_METADATA_NAME:
                    return dict(record.metadata)
    except Exception:
        pass
    return {}


def _metadata_fields(metadata: dict[str, str]) -> dict[str, Any]:
    free_joints: list[str] = []
    try:
        decoded = json.loads(metadata.get("free_joints", "[]"))
        if isinstance(decoded, list):
            free_joints = [str(value) for value in decoded]
    except (TypeError, ValueError, json.JSONDecodeError):
        pass
    return {
        "profile_id": str(metadata.get("profile_id", "")),
        "profile_display_name": str(metadata.get("profile_display_name", "")),
        "robot_name": str(metadata.get("robot_name", "")),
        "controller_config": str(metadata.get("controller_config", "")),
        "free_joints": free_joints,
    }


def _inspect_mcap_file(path: Path) -> dict[str, Any]:
    try:
        from mcap.reader import make_reader

        with path.open("rb") as f:
            reader = make_reader(f)
            session_metadata = {}
            for record in reader.iter_metadata():
                if record.name == RECORDING_METADATA_NAME:
                    session_metadata = dict(record.metadata)
                    break
            s = reader.get_summary()
            if not s or not s.statistics:
                return {
                    "duration_sec": 0.0,
                    "duration_human": "--",
                    "message_count": 0,
                    "topic_count": 0,
                    "channels": [],
                    "avg_rate_hz": 0.0,
                    **_metadata_fields(session_metadata),
                }
            start_ns = s.statistics.message_start_time
            end_ns = s.statistics.message_end_time
            duration = (end_ns - start_ns) / 1e9 if (end_ns > start_ns) else 0.0
            msg_count = s.statistics.message_count
            schemas = {s_id: sch.name for s_id, sch in s.schemas.items()}
            channels = []
            for chan_id, chan in sorted(s.channels.items()):
                count = s.statistics.channel_message_counts.get(chan_id, 0)
                channels.append({
                    "topic": chan.topic,
                    "type": schemas.get(chan.schema_id, "unknown"),
                    "count": count,
                    "rate_hz": round((count / duration) if duration > 0 else 0.0, 1),
                })
            avg_rate = (msg_count / duration) if duration > 0 else 0.0
            return {
                "duration_sec": round(duration, 2),
                "duration_human": (
                    f"{duration:.1f}s"
                    if duration < 60
                    else f"{int(duration // 60)}m {int(duration % 60)}s"
                ),
                "message_count": msg_count,
                "topic_count": len(channels),
                "channels": channels,
                "avg_rate_hz": round(avg_rate, 1),
                **_metadata_fields(session_metadata),
            }
    except Exception:
        return {
            "duration_sec": 0.0,
            "duration_human": "--",
            "message_count": 0,
            "topic_count": 0,
            "channels": [],
            "avg_rate_hz": 0.0,
            **_metadata_fields({}),
        }


def _inspection_cache_path(recording_path: Path) -> Path:
    return recording_path.parent / f".{recording_path.name}.inspection.json"


def _write_inspection_cache(
    recording_path: Path,
    signature: tuple[int, int],
    value: dict[str, Any],
) -> None:
    destination = _inspection_cache_path(recording_path)
    temporary = destination.with_suffix(destination.suffix + ".tmp")
    temporary.write_text(
        json.dumps(
            {"signature": list(signature), "value": value},
            ensure_ascii=False,
            separators=(",", ":"),
        ),
        encoding="utf-8",
    )
    temporary.replace(destination)


def _index_mcap_files(paths: list[str]) -> None:
    """Build compact-list summaries away from WebRTC and control threads."""
    from .mcap_writer_worker import _lower_recording_priority

    _lower_recording_priority()
    for value in paths:
        path = Path(value)
        try:
            stat = path.stat()
            signature = (stat.st_size, stat.st_mtime_ns)
            _write_inspection_cache(path, signature, _inspect_mcap_file(path))
        except (OSError, ValueError, TypeError):
            continue
