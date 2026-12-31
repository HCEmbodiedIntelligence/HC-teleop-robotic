"""Close a ROS capture as sensor MCAP plus RGB MP4 and lossless 16-bit depth MKV (FFV1)."""
import hashlib
import json
import os
import queue
import shutil
import struct
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace
from uuid import NAMESPACE_URL, uuid5

try:
    import fcntl
except ImportError:  # pragma: no cover - non-POSIX fallback
    fcntl = None

from humanoid_upload.bundle import checksum
from humanoid_upload.common import atomic_json, canonical, read_json, Limiter, UploadError
from tools.runtime.cpu_topology import available_cpu_count

from .background_process import bundle_encode_cpus, configure_bundle_encoder

VERSION = 'hc-topic-video/v1'
DEPTH_MKV_CODEC = 'ffv1'
DEPTH_MKV_PIX_FMT = 'gray16le'
_PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'
_EXPORT_LOCK_NAME = '.export.lock'
_STREAM_QUEUE_MAXSIZE = 16


def resolve_encode_thread_count(
    kind: str = 'rgb',
    job: dict | None = None,
    *,
    cpu_count: int | None = None,
    idle_pool: bool = False,
) -> int:
    """Return bounded encoder thread count for RGB H.264 or depth FFV1 streams."""
    from tools.runtime.cpu_topology import is_auto_exported_topology_var

    cores = available_cpu_count(cpu_count)
    if kind == 'depth':
        default = min(2, max(1, cores // 4))
        job_val = (job or {}).get('depth_encode_threads')
        env_var = 'HC_DEPTH_ENCODE_THREADS'
    else:
        default = min(4, max(1, cores // 2))
        job_val = (job or {}).get('video_encode_threads')
        env_var = 'HC_VIDEO_ENCODE_THREADS'
    env_val = os.environ.get(env_var)
    if idle_pool and job_val is None and is_auto_exported_topology_var(env_var, env_val):
        env_val = None
    raw = job_val if job_val is not None else env_val
    if raw is not None and str(raw).strip() != '':
        try:
            parsed = int(raw)
            if parsed > 0:
                return min(cores, parsed)
        except (TypeError, ValueError):
            pass
    # Six independent stream threads already run concurrently on the X1L pool.
    return 1 if idle_pool else max(1, min(cores, default))


def ensure_available():
    import av
    av.codec.Codec('libx264', 'w')
    av.codec.Codec(DEPTH_MKV_CODEC, 'w')


def _inherit_background_policy(job, cpus):
    """Use the existing nice+10 worker only inside an isolated X1L background slice."""
    profile = (job.get('local_robot') or {}).get('profile_id') or job.get('profile_id')
    if (str(profile).strip().lower() != 'x1l' or not cpus
            or os.environ.get('HC_TOPOLOGY_ACTIVE') != '1'
            or os.environ.get('HC_BUNDLE_SCHEDULING', 'auto').strip().lower() != 'auto'):
        return False
    from tools.runtime.cpu_topology import load_cpu_topology
    from tools.runtime.process_policy import current_systemd_slice

    try:
        # The scheduler's safe-system subset (e.g. 8-11) is narrower than
        # the actual background slice (5-11). Check the entire inherited
        # mask against the recording/media fence, including reserved CPUs.
        topo = load_cpu_topology(prefer_mode_specific=True)
        inherited = set(os.sched_getaffinity(0))
        reserved = topo.rt_exclusive_cpus | {
            topo.control_cpu, topo.v23_cpu, topo.ecat_cpu, topo.marvin_rt_cpu, topo.fence_daemon_cpu,
        }
        return (current_systemd_slice() == 'hc-background.slice'
                and os.sched_getscheduler(0) == os.SCHED_OTHER
                and os.getpriority(os.PRIO_PROCESS, 0) >= 10
                and len(inherited) >= 6 and inherited.isdisjoint(reserved)
                and set(cpus) <= inherited <= (topo.media_cpus & topo.recording_cpus))
    except (AttributeError, OSError, ValueError):
        return False


class _SharedReadLimiter(Limiter):
    """Account all checksum reads against one aggregate budget."""

    def __init__(self, rate):
        super().__init__(rate)
        self._lock = threading.Lock()

    def account(self, size):
        with self._lock:
            super().account(size)


def _committed_assets(staging, limiter, encode_cpus):
    paths = sorted(p for p in staging.rglob('*') if p.is_file())

    def inspect(path):
        return {'path': path.relative_to(staging).as_posix(), **checksum(path, limiter)}

    # The encoders are already joined. Use idle scheduling for
    # the three large depth videos and keep the manifest in stable path order.
    workers = min(3, len(encode_cpus), len(paths))
    if workers < 2:
        return [inspect(path) for path in paths]
    largest_first = sorted(paths, key=lambda path: path.stat().st_size, reverse=True)
    with ThreadPoolExecutor(max_workers=workers, thread_name_prefix='bundle-check',
                            initializer=configure_bundle_encoder, initargs=(encode_cpus,)) as pool:
        pending = {path: pool.submit(inspect, path) for path in largest_first}
        return [pending[path].result() for path in paths]


def _compressed_cdr(raw):
    """Keep a view of the encoded image while it waits in the bounded stream queue."""
    from .recording_cdr import Reader

    reader = Reader(raw)
    if len(raw) < 12:
        raise ValueError('Truncated CompressedImage header')
    sec, nanosec = struct.unpack_from(reader.endian + 'iI', raw, 4)
    reader.offset = 12
    frame_id, image_format = reader.string(), reader.string()
    size = reader.uint()
    end = reader.offset + size
    if not size or end > len(raw):
        raise ValueError('Invalid ROS CompressedImage data length')
    stamp = SimpleNamespace(sec=sec, nanosec=nanosec)
    return SimpleNamespace(header=SimpleNamespace(stamp=stamp, frame_id=frame_id),
                           format=image_format, data=memoryview(raw)[reader.offset:end])


def _decode_rgb(message, compressed):
    if not compressed or not isinstance(message.data, memoryview):
        from .lerobot_export import decode_rgb
        return decode_rgb(message, compressed)

    import cv2
    import numpy as np

    mode = getattr(cv2, 'IMREAD_COLOR_RGB', cv2.IMREAD_COLOR)
    pixels = cv2.imdecode(np.frombuffer(message.data, np.uint8), mode)
    if pixels is None:
        raise ValueError('Cannot decode compressed camera image')
    return cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB) if mode == cv2.IMREAD_COLOR else pixels


def _video_frame(frame_type, pixels, fmt):
    # PyAV retains the array while the encoder holds the frame. Older releases
    # may not support borrowed buffers for every pixel format (e.g. gray16le).
    if hasattr(frame_type, 'from_numpy_buffer'):
        try:
            return frame_type.from_numpy_buffer(pixels, format=fmt)
        except (ValueError, NotImplementedError):
            pass
    return frame_type.from_ndarray(pixels, format=fmt)


def decode_depth_16uc1(message, compressed: bool):
    """Decode a 16-bit single-channel depth message into a contiguous ``uint16`` array."""
    import cv2
    import numpy as np

    raw_bytes = message.data if isinstance(message.data, memoryview) else bytes(message.data)
    if compressed:
        from .depth_png16 import try_png
        pixels = try_png(raw_bytes)
        if pixels is not None:
            return pixels
        png_offset = bytes(raw_bytes[:32]).find(_PNG_SIGNATURE)
        encoded = raw_bytes[png_offset:] if png_offset >= 0 else raw_bytes
        image = cv2.imdecode(np.frombuffer(encoded, np.uint8), cv2.IMREAD_UNCHANGED)
        if image is None or image.ndim != 2 or image.dtype != np.uint16:
            raise ValueError('Cannot decode compressed 16-bit depth image')
        return np.ascontiguousarray(image, dtype='<u2')

    encoding = str(getattr(message, 'encoding', '')).lower()
    if encoding not in ('16uc1', 'mono16'):
        raise ValueError(f'Unsupported 16-bit depth encoding: {encoding}')
    height = int(message.height)
    width = int(message.width)
    step = int(message.step)
    if height <= 0 or width <= 0 or step < width * 2:
        raise ValueError(f'Invalid 16-bit depth geometry: {width}x{height} step={step}')
    rows = np.frombuffer(raw_bytes, dtype=np.uint8).reshape(height, step)
    packed = np.ascontiguousarray(rows[:, :width * 2])
    dtype = np.dtype('>u2') if getattr(message, 'is_bigendian', 0) else np.dtype('<u2')
    image = packed.view(dtype).reshape(height, width)
    return np.ascontiguousarray(image, dtype='<u2')


def iter_depth_mkv_frames(path):
    """Yield decoded 2D ``uint16`` depth frames from a lossless FFV1 MKV file."""
    import av
    import numpy as np

    with av.open(str(path), 'r') as container:
        for frame in container.decode(video=0):
            yield np.ascontiguousarray(frame.to_ndarray(format=DEPTH_MKV_PIX_FMT), dtype='<u2')


class _StreamEncodeWorker:
    """Thread-confined decoder/encoder for a single RGB MP4 or 16-bit depth MKV stream."""

    def __init__(
        self,
        *,
        out_path: Path,
        kind: str,
        fps,
        width: int,
        height: int,
        thread_count: int,
        encode_cpus: frozenset[int],
        abort_event: threading.Event,
        inherit_background: bool = False,
    ) -> None:
        self.out_path = out_path
        self.kind = kind
        self.fps = fps
        self.width = int(width)
        self.height = int(height)
        self.thread_count = int(thread_count)
        self.encode_cpus = encode_cpus
        self.inherit_background = inherit_background
        self.abort_event = abort_event
        self.queue: queue.Queue = queue.Queue(maxsize=_STREAM_QUEUE_MAXSIZE)
        self.error: Exception | None = None
        self._thread = threading.Thread(
            target=self._run,
            name=f'vb-{kind}-{out_path.stem[:8]}',
            daemon=True,
        )

    def start(self) -> None:
        self._thread.start()

    def enqueue(self, item) -> None:
        while not self.abort_event.is_set():
            try:
                self.queue.put(item, timeout=0.1)
                return
            except queue.Full:
                continue

    def close(self, *, abort: bool = False) -> None:
        if abort:
            self.abort_event.set()
            try:
                self.queue.put_nowait(None)
            except queue.Full:
                pass
        else:
            while not self.abort_event.is_set():
                try:
                    self.queue.put(None, timeout=0.1)
                    break
                except queue.Full:
                    continue
        if self._thread.is_alive():
            self._thread.join()

    def _run(self) -> None:
        if not self.inherit_background:
            configure_bundle_encoder(self.encode_cpus)
        import av
        import numpy as np

        container = None
        try:
            if self.kind == 'rgb':
                container = av.open(str(self.out_path), 'w', options={'movflags': 'faststart'})
                video = container.add_stream('libx264', rate=self.fps)
                video.width, video.height = self.width, self.height
                video.pix_fmt = 'yuv420p'
                video.codec_context.thread_count = self.thread_count
                video.codec_context.gop_size = max(1, int(round(float(self.fps))))
                video.time_base = video.codec_context.time_base = Fraction(1, 1_000_000)
                video.options = {'preset': 'superfast', 'crf': '18', 'bf': '0'}
            else:
                container = av.open(str(self.out_path), 'w', format='matroska')
                video = container.add_stream(DEPTH_MKV_CODEC, rate=self.fps)
                video.width, video.height = self.width, self.height
                video.pix_fmt = DEPTH_MKV_PIX_FMT
                video.codec_context.thread_count = self.thread_count
                video.time_base = video.codec_context.time_base = Fraction(1, 1_000_000)
                video.options = {'level': '3', 'coder': '0', 'g': '1', 'slices': '4'}

            while not self.abort_event.is_set():
                try:
                    item = self.queue.get(timeout=0.05)
                except queue.Empty:
                    continue
                if item is None:
                    break
                pts, predecoded, raw_payload = item
                if predecoded is not None:
                    pixels = predecoded
                else:
                    value, is_compressed = raw_payload
                    if self.kind == 'rgb':
                        pixels = _decode_rgb(value, is_compressed)
                    else:
                        pixels = decode_depth_16uc1(value, is_compressed)
                if (self.height, self.width) != pixels.shape[:2]:
                    msg = (
                        '同一相机的图像尺寸在录制中改变'
                        if self.kind == 'rgb'
                        else '同一深度相机的图像尺寸在录制中改变'
                    )
                    raise UploadError('CAMERA_LAYOUT_CHANGED', msg)
                if self.kind == 'rgb':
                    frame = _video_frame(av.VideoFrame, np.ascontiguousarray(pixels), 'rgb24')
                else:
                    frame = _video_frame(av.VideoFrame, np.ascontiguousarray(pixels, dtype='<u2'), DEPTH_MKV_PIX_FMT)
                frame.pts = pts
                frame.time_base = Fraction(1, 1_000_000)
                for packet in video.encode(frame):
                    container.mux(packet)

            if not self.abort_event.is_set():
                for packet in video.encode():
                    container.mux(packet)
        except Exception as exc:
            self.error = exc
            self.abort_event.set()
        finally:
            while True:
                try:
                    self.queue.get_nowait()
                except queue.Empty:
                    break
            if container is not None:
                try:
                    container.close()
                except Exception:
                    pass


def _latest_tree_mtime(root: Path) -> float:
    latest = root.stat().st_mtime
    for child in root.iterdir():
        try:
            if child.is_symlink():
                continue
            latest = max(latest, child.stat().st_mtime)
            if child.is_dir():
                for sub in child.iterdir():
                    if not sub.is_symlink():
                        latest = max(latest, sub.stat().st_mtime)
        except OSError:
            continue
    return latest


def cleanup_stale_exports(parent: Path, *, min_age_seconds: float = 60.0) -> int:
    """Remove abandoned ``.export-*`` staging directories safely."""
    removed = 0
    parent = Path(parent)
    if not parent.is_dir() or parent.is_symlink():
        return 0
    now = time.time()
    for entry in list(parent.glob('.export-*')):
        try:
            if entry.is_symlink() or not entry.is_dir():
                continue
            lock_path = entry / _EXPORT_LOCK_NAME
            if lock_path.exists():
                if lock_path.is_symlink():
                    continue
                if fcntl is not None:
                    fd = None
                    try:
                        fd = os.open(lock_path, os.O_RDONLY)
                        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    except BlockingIOError:
                        continue
                    finally:
                        if fd is not None:
                            try:
                                os.close(fd)
                            except OSError:
                                pass
                elif now - _latest_tree_mtime(entry) < min_age_seconds:
                    continue
            else:
                if now - _latest_tree_mtime(entry) < min_age_seconds:
                    continue
            shutil.rmtree(entry, ignore_errors=True)
            if not entry.exists():
                removed += 1
        except OSError:
            continue
    return removed


def _is_enospc_error(exc: BaseException | None) -> bool:
    import errno as _errno

    seen: set[int] = set()
    cur = exc
    while cur is not None and id(cur) not in seen:
        seen.add(id(cur))
        if isinstance(cur, OSError) and getattr(cur, 'errno', None) == _errno.ENOSPC:
            return True
        text = str(cur).lower()
        if 'no space left on device' in text or 'enospc' in text:
            return True
        cur = getattr(cur, '__cause__', None) or getattr(cur, '__context__', None)
    return False


def prepare(source, target, job, *, read_bytes_per_second=256*1024**2):
    """Conversion is offline. Source MCAP is retained for recovery, never overwritten."""
    from mcap.records import Channel, Message, Metadata, Schema
    from mcap.stream_reader import StreamReader
    from mcap.writer import Writer

    limiter = _SharedReadLimiter(read_bytes_per_second)

    source, target = Path(source), Path(target)
    if source.is_symlink() or any(p.is_symlink() for p in (*source.parents, target, *target.parents)):
        raise UploadError('UNSAFE_PATH')
    session_file = target / 'session.json'
    if session_file.exists():
        session = read_json(session_file)
        if session['session_id'] != job['recording_id']:
            raise UploadError('ARTIFACT_IDENTITY_CONFLICT', '原始包与录制身份不一致')
        manifest = read_json(target / 'manifest.json')
        if (manifest.get('session_sha256') != hashlib.sha256(canonical(session)).hexdigest()
                or session.get('capture_snapshot') != job.get('capture_snapshot')):
            raise UploadError('ASSET_INTEGRITY', '已整理原始包的采集信息发生变化，不能覆盖')
        for entry in manifest['committed']:
            relative = Path(entry['path'])
            if relative.is_absolute() or '..' in relative.parts or (target / relative).is_symlink():
                raise UploadError('UNSAFE_PATH')
            if checksum(target / entry['path'], limiter) != {k: entry[k] for k in ('size_bytes', 'sha256', 'crc64')}:
                raise UploadError('ASSET_INTEGRITY', '已整理原始包发生变化，不能覆盖')
    else:
        # A failed staging directory is retained as evidence, and a retry gets a new one.
        from uuid import uuid4
        from .export_progress import ExportProgress, progress_path
        source_size = 0
        try:
            source_size = max(0, int(source.stat().st_size))
        except OSError:
            source_size = 0
        progress_file = progress_path(target)
        progress = ExportProgress(progress_file)
        progress.update('正在准备录制包', 2, 0, source_size, 'B', state='exporting', force=True, reset=True)
        staging = target.parent / ('.export-' + uuid4().hex)
        staging.mkdir(parents=True)
        lock_path = staging / _EXPORT_LOCK_NAME
        lock_fd = None
        try:
            lock_fd = os.open(lock_path, os.O_CREAT | os.O_RDWR, 0o600)
            if fcntl is not None:
                fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except Exception:
            if lock_fd is not None:
                os.close(lock_fd)
                lock_fd = None

        videos, counts, channels, schemas, decoders, origins, last_pts = {}, {}, {}, {}, {}, {}, {}
        workers: dict[int, _StreamEncodeWorker] = {}
        abort_event = threading.Event()
        encode_cpus = bundle_encode_cpus(job)
        inherit_background = _inherit_background_policy(job, encode_cpus)
        fps = Fraction(str(job.get('video_fps', 30)))

        def first_worker_error() -> Exception | None:
            for worker in workers.values():
                if worker.error is not None:
                    return worker.error
            return None

        staging_committed = False
        remove_staging_on_enospc = False
        try:
            try:
                with ExitStack() as stack:
                    original = stack.enter_context(source.open('rb'))
                    output = stack.enter_context((staging / 'raw.mcap').open('wb'))
                    writer = Writer(output, enable_crcs=True, enable_data_crcs=True)
                    writer.start(profile=VERSION)
                    source_schemas, source_channels = {}, {}
                    # The indexed reader's insertion-order queue can buffer every chunk
                    # before yielding a message. Read physical records once instead, so
                    # memory follows chunk/encoder size, not the full capture size.
                    try:
                        _record_idx = 0
                        for record in StreamReader(original, validate_crcs=True).records:
                            _record_idx += 1
                            if source_size > 0 and (_record_idx & 63) == 0:
                                try:
                                    pos = original.tell()
                                except OSError:
                                    pos = 0
                                pct = 5.0 + 80.0 * min(1.0, pos / source_size)
                                progress.update('正在封装视频与传感器数据', pct, pos, source_size, 'B')
                            if abort_event.is_set():
                                err = first_worker_error()
                                if err is not None:
                                    raise err
                            if isinstance(record, Schema):
                                source_schemas[record.id] = record
                                continue
                            if isinstance(record, Channel):
                                source_channels[record.id] = record
                                continue
                            if isinstance(record, Metadata):
                                writer.add_metadata(record.name, record.metadata)
                                continue
                            if not isinstance(record, Message):
                                continue
                            message = record
                            channel = source_channels[message.channel_id]
                            schema = source_schemas[channel.schema_id] if channel.schema_id else None
                            payload, encoding = message.data, channel.message_encoding
                            is_image = schema and schema.name.endswith(('/Image', '/CompressedImage'))
                            value = None
                            if is_image:
                                if channel.message_encoding == 'json':
                                    value = SimpleNamespace(**json.loads(payload))
                                elif (channel.message_encoding == 'cdr' and schema.name == 'sensor_msgs/msg/CompressedImage'
                                      and payload[:2] in (b'\x00\x00', b'\x00\x01')):
                                    value = _compressed_cdr(payload)
                                else:
                                    if schema.id not in decoders:
                                        try:
                                            from rclpy.serialization import deserialize_message
                                            from rosidl_runtime_py.utilities import get_message
                                            message_type = get_message(schema.name)
                                            decoders[schema.id] = lambda data, cls=message_type: deserialize_message(data, cls)
                                        except ImportError:
                                            from mcap_ros2.decoder import DecoderFactory
                                            decoders[schema.id] = DecoderFactory().decoder_for(channel.message_encoding, schema)
                                    value = decoders[schema.id](payload)
                            image_encoding = str(getattr(value, 'encoding', '')).lower()
                            compressed_format = str(getattr(value, 'format', '')).lower()
                            compressed_base = compressed_format.split(';')[0].strip()
                            depth = (image_encoding in ('16uc1', 'mono16', '32fc1')
                                     or compressed_base in ('16uc1', 'mono16', '32fc1')
                                     or 'depth' in compressed_format)
                            is_compressed = bool(schema and schema.name.endswith('/CompressedImage'))
                            depth_16bit = (
                                depth
                                and image_encoding != '32fc1'
                                and compressed_base != '32fc1'
                                and (
                                    image_encoding in ('16uc1', 'mono16')
                                    or compressed_base in ('16uc1', 'mono16')
                                    or (is_compressed and 'depth' in compressed_format)
                                )
                            )
                            if is_image and not depth:
                                predecoded = None
                                if channel.id not in workers:
                                    predecoded = _decode_rgb(value, is_compressed)
                                    relative = 'videos/' + hashlib.sha256((channel.topic + ':' + str(channel.id)).encode()).hexdigest()[:16] + '.mp4'
                                    (staging / 'videos').mkdir(exist_ok=True)
                                    height, width = int(predecoded.shape[0]), int(predecoded.shape[1])
                                    worker = _StreamEncodeWorker(
                                        out_path=staging / relative,
                                        kind='rgb',
                                        inherit_background=inherit_background,
                                        fps=fps,
                                        width=width,
                                        height=height,
                                        encode_cpus=encode_cpus,
                                        thread_count=resolve_encode_thread_count(
                                            'rgb',
                                            job,
                                            idle_pool=bool(encode_cpus),
                                            cpu_count=(len(encode_cpus) if encode_cpus else None),
                                        ),
                                        abort_event=abort_event,
                                    )
                                    worker.start()
                                    workers[channel.id] = worker
                                    videos[channel.id] = (relative, channel.topic, 'rgb', 'h264', 'yuv420p', width, height)
                                    counts[channel.id] = 0
                                    origins[channel.id] = message.log_time
                                relative, _topic, _kind, _codec, _pix_fmt, width, height = videos[channel.id]
                                pts = (message.log_time - origins[channel.id]) // 1000
                                if pts <= last_pts.get(channel.id, -1):
                                    raise UploadError('CAMERA_TIME_INVALID', '同一相机的录制时间戳重复或倒退，源 MCAP 已保留')
                                last_pts[channel.id] = pts
                                header = getattr(value, 'header', None)
                                stamp = getattr(header, 'stamp', None)
                                source_header = ({'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
                                                  'frame_id': getattr(header, 'frame_id', '')} if stamp else None)
                                workers[channel.id].enqueue(
                                    (pts, predecoded, None if predecoded is not None else (value, is_compressed))
                                )
                                err = first_worker_error()
                                if err is not None:
                                    raise err
                                payload = canonical({'video_path': relative, 'frame_index': counts[channel.id],
                                                     'height': height, 'width': width, 'header': source_header})
                                counts[channel.id] += 1
                                encoding = VERSION
                            elif is_image and depth_16bit:
                                predecoded = None
                                if channel.id not in workers:
                                    predecoded = decode_depth_16uc1(value, is_compressed)
                                    relative = 'videos/' + hashlib.sha256((channel.topic + ':' + str(channel.id)).encode()).hexdigest()[:16] + '.mkv'
                                    (staging / 'videos').mkdir(exist_ok=True)
                                    height, width = int(predecoded.shape[0]), int(predecoded.shape[1])
                                    worker = _StreamEncodeWorker(
                                        out_path=staging / relative,
                                        kind='depth',
                                        inherit_background=inherit_background,
                                        fps=fps,
                                        width=width,
                                        height=height,
                                        encode_cpus=encode_cpus,
                                        thread_count=resolve_encode_thread_count(
                                            'depth',
                                            job,
                                            idle_pool=bool(encode_cpus),
                                            cpu_count=(len(encode_cpus) if encode_cpus else None),
                                        ),
                                        abort_event=abort_event,
                                    )
                                    worker.start()
                                    workers[channel.id] = worker
                                    videos[channel.id] = (relative, channel.topic, 'depth', DEPTH_MKV_CODEC, DEPTH_MKV_PIX_FMT, width, height)
                                    counts[channel.id] = 0
                                    origins[channel.id] = message.log_time
                                relative, _topic, _kind, _codec, _pix_fmt, width, height = videos[channel.id]
                                pts = (message.log_time - origins[channel.id]) // 1000
                                if pts <= last_pts.get(channel.id, -1):
                                    raise UploadError('CAMERA_TIME_INVALID', '同一深度相机的录制时间戳重复或倒退，源 MCAP 已保留')
                                last_pts[channel.id] = pts
                                header = getattr(value, 'header', None)
                                stamp = getattr(header, 'stamp', None)
                                source_header = ({'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
                                                  'frame_id': getattr(header, 'frame_id', '')} if stamp else None)
                                workers[channel.id].enqueue(
                                    (pts, predecoded, None if predecoded is not None else (value, is_compressed))
                                )
                                err = first_worker_error()
                                if err is not None:
                                    raise err
                                payload = canonical({
                                    'video_path': relative,
                                    'frame_index': counts[channel.id],
                                    'height': height,
                                    'width': width,
                                    'header': source_header,
                                    'kind': 'depth',
                                    'codec': DEPTH_MKV_CODEC,
                                    'pix_fmt': DEPTH_MKV_PIX_FMT,
                                    'source_encoding': image_encoding or compressed_format,
                                })
                                counts[channel.id] += 1
                                encoding = VERSION
                            key = (channel.id, encoding)
                            if key not in channels:
                                if schema and schema.id not in schemas:
                                    schemas[schema.id] = writer.register_schema(schema.name, schema.encoding, schema.data)
                                channels[key] = writer.register_channel(channel.topic, encoding, schemas.get(channel.schema_id, 0), channel.metadata)
                            writer.add_message(channels[key], message.log_time, payload, message.publish_time, message.sequence)
                    except BaseException as _exc:
                        for worker in workers.values():
                            worker.close(abort=True)
                        progress.update('打包失败', 0, state='error', error=str(_exc), force=True)
                        raise
                    progress.update('正在完成视频编码与校验', 88, source_size, source_size, 'B', force=True)
                    for worker in workers.values():
                        worker.close(abort=False)
                    err = first_worker_error()
                    if err is not None:
                        progress.update('打包失败', 0, state='error', error=str(err), force=True)
                        raise err
                    writer.finish()
            finally:
                if lock_fd is not None:
                    try:
                        os.close(lock_fd)
                    except OSError:
                        pass
                    lock_fd = None
            if lock_path.exists():
                try:
                    lock_path.unlink()
                except OSError:
                    pass

            session = {
                'schema_version': VERSION,
                'session_id': job['recording_id'],
                'capture_started_at': job['started_at'],
                'capture_ended_at': job['ended_at'],
                'capture_snapshot': job.get('capture_snapshot'),
                'videos': [
                    {
                        'path': entry[0],
                        'topic': entry[1],
                        'kind': entry[2],
                        'codec': entry[3],
                        'pix_fmt': entry[4],
                        'frame_count': counts[key],
                    }
                    for key, entry in videos.items()
                ],
            }
            correction = source.with_suffix('.correction.json')
            if correction.is_file():
                shutil.copyfile(correction, staging / 'correction.json')
            session_capture = source.with_suffix('.session.json')
            if session_capture.is_file():
                shutil.copyfile(session_capture, staging / 'intervention-session.json')
            from .takeover_log import takeover_file
            takeovers = takeover_file(source)
            if takeovers:
                shutil.copyfile(takeovers, staging / 'takeovers.json')
            committed = _committed_assets(staging, limiter, encode_cpus)
            atomic_json(staging / 'manifest.json', {'state': 'completed', 'committed': committed,
                        'session_sha256': hashlib.sha256(canonical(session)).hexdigest()})
            atomic_json(staging / 'session.json', session)
            for path in staging.rglob('*'):
                if path.is_file():
                    with path.open('rb') as stream:
                        os.fsync(stream.fileno())
            for path in [*sorted((p for p in staging.rglob('*') if p.is_dir()), reverse=True), staging]:
                fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
                try: os.fsync(fd)
                finally: os.close(fd)
            progress.update('正在校验并提交录制包', 96, source_size, source_size, 'B', force=True)
            staging.rename(target)
            staging_committed = True
            fd = os.open(target.parent, os.O_RDONLY | os.O_DIRECTORY)
            try: os.fsync(fd)
            finally: os.close(fd)
            try:
                progress_file.unlink(missing_ok=True)
            except OSError:
                pass
            cleanup_stale_exports(target.parent)
        except BaseException as _outer_exc:
            if not staging_committed:
                progress.update('打包失败', 0, state='error', error=str(_outer_exc), force=True)
                if _is_enospc_error(_outer_exc):
                    remove_staging_on_enospc = True
            raise
        finally:
            if remove_staging_on_enospc and not staging_committed and staging.exists():
                shutil.rmtree(staging, ignore_errors=True)
    if not job.get('binding'):
        return target
    binding = job['binding']
    marker_path = target / 'recording-complete.json'
    identity = uuid5(NAMESPACE_URL, VERSION + ':' + job['recording_id'])
    assets = []
    for path in sorted(target.rglob('*')):
        if not path.is_file() or path == marker_path:
            continue
        relative, facts = path.relative_to(target).as_posix(), checksum(path, limiter)
        assets.append({'path': relative, 'size': facts['size_bytes'], 'sha256': facts['sha256'],
                       'crc64': int(facts['crc64']), 'part_count': 1, 'role': 'AUXILIARY',
                       'camera_id': None, 'media_type': (
                           'video/mp4' if path.suffix == '.mp4'
                           else 'video/x-matroska' if path.suffix == '.mkv'
                           else 'application/mcap' if path.suffix == '.mcap'
                           else 'application/json'
                       )})
    command = {'schema_version': 'openarm-raw-recording-upload/v1', 'recording_id': job['recording_id'],
               'rollout_id': 'capture-' + identity.hex, 'data_package_id': 'capture-' + identity.hex,
               'collection_job_id': 'capture-' + identity.hex, 'collection_task_id': binding['collection_task_id'],
               'robot_id': binding['robot_id'], 'device_id': job['local_robot']['local_robot_id'],
               'capture_started_at': job['started_at'], 'capture_ended_at': job['ended_at'], 'assets': assets}
    marker = {'schema_version': 'openarm-recording-complete/v2', 'export_id': str(identity),
              'session_id': job['recording_id'], 'robot_id': command['robot_id'],
              'local_robot_id': command['device_id'], 'collection_task_id': command['collection_task_id'],
              'synthetic': False, 'content_sha256': hashlib.sha256(canonical(assets)).hexdigest(),
              'recording_upload': command}
    if marker_path.exists() and read_json(marker_path) != marker:
        raise UploadError('TASK_BINDING_MISMATCH', '已封存原始包不能改变任务归属')
    if not marker_path.exists():
        atomic_json(marker_path, marker)
    return target
