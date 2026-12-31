"""The bundle fast path must keep ROS headers, color values and lossless depth."""
from fractions import Fraction
import json
import struct
from types import SimpleNamespace

import av
import cv2
from mcap.reader import make_reader
from mcap.writer import Writer
import numpy as np
import pytest

from middleware.core.recording import video_bundle as bundle


def _cdr(fmt, data, endian='<'):
    raw = bytearray(b'\x00\x01\x00\x00' if endian == '<' else b'\x00' * 4)
    raw.extend(struct.pack(endian + 'iI', -1, 999_000_000))
    for text in ('head_光', fmt):
        encoded = text.encode() + b'\0'
        raw.extend(struct.pack(endian + 'I', len(encoded)) + encoded)
        raw.extend(b'\0' * (-len(raw) % 4))
    return bytes(raw) + struct.pack(endian + 'I', len(data)) + data


@pytest.mark.parametrize('endian', ['<', '>'])
def test_cdr_view_has_original_color_and_rejects_truncation(endian, monkeypatch):
    image = np.random.default_rng(5).integers(0, 256, size=(32, 48, 3), dtype=np.uint8)
    encoded = cv2.imencode('.jpg', image)[1]
    raw = _cdr('rgb8; jpeg compressed bgr8', encoded.tobytes(), endian)
    msg = bundle._compressed_cdr(raw)
    assert msg.data.obj is raw
    expected = cv2.cvtColor(cv2.imdecode(encoded, cv2.IMREAD_COLOR), cv2.COLOR_BGR2RGB)
    assert np.array_equal(bundle._decode_rgb(msg, True), expected)
    monkeypatch.delattr(cv2, 'IMREAD_COLOR_RGB', raising=False)
    assert np.array_equal(bundle._decode_rgb(msg, True), expected)
    with pytest.raises(ValueError):
        bundle._compressed_cdr(raw[:-1])


def test_cdr_bundle_preserves_video_refs_pts_and_depth(tmp_path):
    source = tmp_path / 'source.mcap'
    times = [0, 31_000, 78_000]
    depths = []
    with source.open('wb') as stream:
        writer = Writer(stream)
        writer.start(profile='ros2')
        schema = writer.register_schema('sensor_msgs/msg/CompressedImage', 'ros2msg', b'')
        rgb = writer.register_channel('/rgb', 'cdr', schema)
        depth = writer.register_channel('/depth', 'cdr', schema)
        for i, pts in enumerate(times):
            t = 1_700_000_000_000_000_000 + pts * 1000
            pixels = np.full((32, 48, 3), [30 + i, 50, 200], dtype=np.uint8)
            depths.append(np.random.default_rng(i).integers(0, 65536, (32, 48), dtype=np.uint16))
            jpeg = cv2.imencode('.jpg', pixels)[1].tobytes()
            png = cv2.imencode('.png', depths[-1])[1].tobytes()
            writer.add_message(rgb, t, _cdr('jpeg', jpeg), t - 5, i)
            writer.add_message(depth, t, _cdr('16UC1; compressedDepth png', b'\0' * 12 + png), t - 5, i)
        writer.finish()
    job = dict(recording_id='cdr', started_at='2026-01-01T00:00:00Z', ended_at='2026-01-01T00:00:01Z')
    target = bundle.prepare(source, tmp_path / 'bundle', job)
    with (target / 'raw.mcap').open('rb') as stream:
        records = list(make_reader(stream, validate_crcs=True).iter_messages())
    assert len(records) == 2 * len(times)
    for _, channel, msg in records:
        ref = json.loads(msg.data)
        assert channel.message_encoding == bundle.VERSION
        assert ref['header'] == {'frame_id': 'head_光', 'stamp': {'sec': -1, 'nanosec': 999_000_000}}
        assert ref['frame_index'] == msg.sequence
        assert msg.log_time == msg.publish_time + 5 == 1_700_000_000_000_000_000 + times[msg.sequence] * 1000
        if msg.sequence == 0:
            with av.open(str(target / ref['video_path'])) as video:
                frames = list(video.decode(video=0))
            assert [f.pts * f.time_base for f in frames] == [Fraction(t, 1_000_000) for t in times]
            if channel.topic == '/depth':
                for frame, expected in zip(frames, depths):
                    assert np.array_equal(frame.to_ndarray(format='gray16le'), expected)


def test_older_pyav_falls_back_for_unsupported_pixel_format():
    def unsupported(*args, **kwargs):
        raise ValueError('unsupported')

    legacy = SimpleNamespace(from_numpy_buffer=unsupported, from_ndarray=av.VideoFrame.from_ndarray)
    pixels = np.arange(32 * 48, dtype=np.uint16).reshape((32, 48))
    frame = bundle._video_frame(legacy, pixels, 'gray16le')
    assert np.array_equal(frame.to_ndarray(), pixels)
