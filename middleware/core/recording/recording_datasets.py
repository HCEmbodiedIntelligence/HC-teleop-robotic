"""Lightweight LeRobot dataset inspection, without importing torch/LeRobot."""
from __future__ import annotations

import json
import tempfile
import zipfile
from datetime import datetime
from pathlib import Path
from urllib.parse import quote

from .takeover_log import read_dagger_info, takeover_file


MAX_BATCH_DOWNLOAD_SELECTION = 10_000


def file_identity(stat) -> list[int]:
    """JSON-stable identity for a sealed local recording across queue restarts."""
    return [stat.st_dev, stat.st_ino, stat.st_ctime_ns, stat.st_size]


def resolve_dataset(directory: Path, identifier: str) -> Path:
    """Keep file IDs distinct from dataset IDs, rejecting traversal and symlinks."""
    prefix = next((p for p in ('lerobot:', 'bundle:') if identifier.startswith(p)), '')
    is_dataset = bool(prefix)
    name = identifier[len(prefix):] if prefix else identifier
    if not name or name in ('.', '..') or '/' in name or '\\' in name or name.startswith('.'):
        raise ValueError('invalid recording identifier')
    parent = directory / ('bundles' if prefix == 'bundle:' else 'lerobot') if is_dataset else directory
    target = parent / name
    if parent.is_symlink() or target.is_symlink() or target.resolve().parent != parent.resolve():
        raise ValueError('recording path escapes storage directory')
    if is_dataset:
        if not target.is_dir() or not (target / ('session.json' if prefix == 'bundle:' else 'meta/info.json')).is_file():
            raise FileNotFoundError(f'dataset not found: {name}')
    elif not target.is_file() or target.suffix not in ('.mcap', '.jsonl'):
        raise FileNotFoundError(f'recording not found: {name}')
    return target


def dataset_files(target: Path) -> list[Path]:
    files = []
    for path in target.rglob('*'):
        if path.is_symlink():
            raise ValueError('dataset contains symlinks')
        if path.is_file():
            files.append(path)
    return sorted(files)


def inspect_dataset(target: Path) -> dict:
    info = json.loads((target / 'meta/info.json').read_text())
    files = dataset_files(target)
    frames, fps = int(info['total_frames']), float(info['fps'])
    if frames < 0 or fps <= 0:
        raise ValueError('invalid dataset frame count or FPS')
    identifier = 'lerobot:' + target.name
    features = info.get('features', {})
    cameras = [key for key, value in features.items() if value.get('dtype') in ('video', 'image')]
    size = sum(path.stat().st_size for path in files)
    stamp = max(path.stat().st_mtime for path in files)
    videos = []
    for path in files:
        if path.suffix == '.mp4' and path.relative_to(target).parts[0] == 'videos':
            relative = path.relative_to(target).as_posix()
            videos.append({'feature': path.relative_to(target).parts[1], 'path': relative,
                           'url': f'/api/recordings/{quote(identifier, safe="")}/video?path={quote(relative, safe="")}'})
    sync_path = target / 'meta/teleop_sync.json'
    sync = json.loads(sync_path.read_text()) if sync_path.exists() else {}
    return {
        'id': identifier, 'filename': target.name, 'format': 'LeRobot',
        'size_bytes': size, 'size_human': human_size(size),
        'created_at': datetime.fromtimestamp(target.stat().st_ctime).strftime('%Y-%m-%d %H:%M:%S'),
        'modified_at': datetime.fromtimestamp(stamp).strftime('%Y-%m-%d %H:%M:%S'),
        'timestamp': stamp, 'is_current': False, 'marked': False,
        'frames': frames, 'total_episodes': int(info['total_episodes']), 'fps': fps,
        'camera_count': len(cameras), 'feature_count': len(features), 'task': sync.get('task', ''),
        'duration_sec': frames / fps, 'duration_human': f'{frames / fps:.1f}s',
        'profile_id': info.get('robot_type', ''), 'profile_display_name': info.get('robot_type', ''),
        'message_count': frames, 'topic_count': len(features), 'avg_rate_hz': fps,
        'channels': [{'topic': key, 'type': f"{value.get('dtype', '')} {value.get('shape', [])}",
                      'count': frames, 'rate_hz': fps} for key, value in features.items()],
        'videos': videos,
    }


def human_size(size: int) -> str:
    for unit in ('B', 'KB', 'MB', 'GB'):
        if size < 1024 or unit == 'GB':
            return f'{size:.1f} {unit}'
        size /= 1024


def archive_dataset(target: Path) -> Path:
    """Use a temporary ZIP on disk so downloads do not hold video bytes in RAM."""
    files = dataset_files(target)
    with tempfile.NamedTemporaryFile(prefix='hc-lerobot-', suffix='.zip', delete=False) as handle:
        archive = Path(handle.name)
    try:
        with zipfile.ZipFile(archive, 'w', compression=zipfile.ZIP_STORED) as output:
            for path in files:
                output.write(path, Path(target.name) / path.relative_to(target))
        return archive
    except BaseException:
        archive.unlink(missing_ok=True)
        raise


def validate_download_selection(identifiers: list[str]) -> list[str]:
    """Bound request work while allowing whole recording collections to download."""
    if not isinstance(identifiers, list) or not identifiers:
        raise ValueError('invalid dataset selection')
    if len(identifiers) > MAX_BATCH_DOWNLOAD_SELECTION:
        raise ValueError(f'batch download supports at most {MAX_BATCH_DOWNLOAD_SELECTION} datasets; '
                         'split the selection into smaller batches')
    if (not all(isinstance(value, str) for value in identifiers)
            or len(set(identifiers)) != len(identifiers)):
        raise ValueError('invalid dataset selection')
    return identifiers


def archive_datasets(directory: Path, identifiers: list[str]) -> Path:
    """Create one collision-free ZIP for a validated mixed dataset selection."""
    identifiers = validate_download_selection(identifiers)
    targets = [(identifier, resolve_dataset(directory, identifier)) for identifier in identifiers]
    with tempfile.NamedTemporaryFile(prefix='hc-datasets-', suffix='.zip', delete=False) as handle:
        archive = Path(handle.name)
    try:
        with zipfile.ZipFile(archive, 'w', compression=zipfile.ZIP_STORED, allowZip64=True) as output:
            for identifier, target in targets:
                if identifier.startswith('lerobot:'):
                    prefix = Path('lerobot') / target.name
                elif identifier.startswith('bundle:'):
                    prefix = Path('capture_bundle') / target.name
                else:
                    prefix = Path('mcap')
                if target.is_file():
                    output.write(target, prefix / target.name)
                    takeovers = takeover_file(target)
                    if takeovers:
                        output.write(takeovers, prefix / takeovers.name)
                else:
                    for path in dataset_files(target):
                        output.write(path, prefix / path.relative_to(target))
        return archive
    except BaseException:
        archive.unlink(missing_ok=True)
        raise


def dataset_video(target: Path, relative: str) -> Path:
    candidate = target / relative
    if candidate.suffix not in ('.mp4', '.mkv') or candidate not in dataset_files(target) or not candidate.resolve().is_relative_to((target / 'videos').resolve()):
        raise FileNotFoundError('dataset video not found')
    return candidate


def pending_datasets(
    directory: Path,
    existing_ids: set,
    *,
    prefix: str = 'lerobot:',
    format_label: str = 'LeRobot',
) -> list[dict]:
    from .export_progress import read_progress
    entries = []
    for path in directory.glob('.*.progress.json'):
        if path.is_symlink():
            continue
        name = path.name[1:-len('.progress.json')]
        identifier = prefix + name
        if identifier in existing_ids or not name or name.startswith('.'):
            continue
        progress = read_progress(path)
        liveness_pid = progress.get('pid') or progress.get('queued_by_pid')
        if progress.get('state') == 'exporting' and liveness_pid:
            import os
            try:
                os.kill(int(liveness_pid), 0)
            except ProcessLookupError:
                err_msg = '打包进程已退出，原始 MCAP 已保留' if prefix == 'bundle:' else '转换进程已退出，原始 MCAP 已保留'
                progress = {**progress, 'state': 'error', 'stage': '转换中断', 'error': err_msg}
            except (PermissionError, ValueError):
                pass
        if progress.get('state') not in ('exporting', 'error'):
            continue
        is_exporting = progress['state'] == 'exporting'
        entries.append({'id': identifier, 'filename': name, 'format': format_label,
                        'export_state': progress['state'], 'export_progress': progress,
                        'export_error': progress.get('error', ''), 'is_current': is_exporting,
                        'size_bytes': 0, 'size_human': '--', 'duration_human': '--',
                        'created_at': datetime.fromtimestamp(path.stat().st_ctime).strftime('%Y-%m-%d %H:%M:%S'),
                        'timestamp': path.stat().st_mtime, 'channels': [], 'videos': [],
                        'message_count': 0, 'topic_count': 0})
    return entries


def inspect_bundle(target: Path) -> dict:
    from .topic_recorder import _inspect_mcap_file
    session = json.loads((target / 'session.json').read_text())
    files = dataset_files(target)
    stamp = max(p.stat().st_mtime for p in files)
    size = sum(p.stat().st_size for p in files)
    identifier = 'bundle:' + target.name
    has_depth_mkv = any(str(video.get('path', '')).endswith('.mkv') for video in session.get('videos', []))
    return {**_inspect_mcap_file(target / 'raw.mcap'), **read_dagger_info(target), 'id': identifier, 'filename': target.name,
            'format': 'CAPTURE_BUNDLE', 'has_depth_mkv': has_depth_mkv, 'timestamp': stamp, 'is_current': False,
            'size_bytes': size, 'size_human': human_size(size),
            'created_at': session['capture_started_at'], 'modified_at': session['capture_ended_at'],
            'videos': [{'feature': video.get('topic', video['path']), 'path': video['path'],
                        'kind': video.get('kind', 'depth' if str(video['path']).endswith('.mkv') else 'rgb'),
                        'codec': video.get('codec', 'ffv1' if str(video['path']).endswith('.mkv') else 'h264'),
                        'playable': str(video['path']).endswith('.mp4'),
                        'url': f'/api/recordings/{quote(identifier, safe="")}/video?path={quote(video["path"], safe="")}'}
                       for video in session['videos']]}
