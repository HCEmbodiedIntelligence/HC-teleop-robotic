"""Optional PNG accelerator: real native parity and fail-closed format checks."""
from concurrent.futures import ThreadPoolExecutor
import ctypes
import gc
import importlib.util
import os
from pathlib import Path
import struct
import subprocess
import threading
from types import SimpleNamespace
from unittest.mock import patch
import zlib

import cv2
import numpy as np
import pytest

from middleware.core.recording import depth_png16 as png


def _chunk(name, data):
    return struct.pack('>I', len(data)) + name + data + struct.pack('>I', zlib.crc32(name + data))


def _parts(image, mode=1):
    height, width = image.shape
    raw = image.astype('>u2').view('u1').reshape(height, width * 2)
    rows = np.empty((height, 1 + width * 2), dtype=np.uint8)
    rows[:, 0] = mode
    rows[:, 1:] = raw
    if mode == 1:
        rows[:, 3:] = raw[:, 2:] - raw[:, :-2]
    elif mode == 2:
        rows[1:, 1:] = raw[1:] - raw[:-1]
    header = struct.pack('>IIBBBBB', width, height, 16, 0, 0, 0, 0)
    return b'\x89PNG\r\n\x1a\n' + _chunk(b'IHDR', header), zlib.compress(rows, 1), _chunk(b'IEND', b'')


@pytest.fixture(scope='module', params=['vector', 'scalar'])
def native(request, tmp_path_factory):
    # Build only in the test sandbox. Production imports must never invoke a compiler.
    folder = tmp_path_factory.mktemp(request.param)
    source = Path(png.__file__).with_name('cpp') / 'depth_png16.c'
    flags = ['-DPNG16_SCALAR'] if request.param == 'scalar' else []
    subprocess.run(['cc', '-std=c11', '-O3', '-Wall', '-Wextra', '-Werror', '-fPIC', '-shared',
                    *flags, str(source), '-ldeflate', '-o', str(folder / '_depth_png16.so')], check=True)
    module = folder / 'depth_png16.py'
    module.write_bytes(Path(png.__file__).read_bytes())
    spec = importlib.util.spec_from_file_location('test_decoder', module)
    decoder = importlib.util.module_from_spec(spec)
    with patch.dict(os.environ, {'HC_NATIVE_EXT': '1'}):
        spec.loader.exec_module(decoder)
    assert decoder._lib is not None
    return decoder


@pytest.mark.parametrize('height,mode', [(400, 0), (400, 1), (480, 1)])
def test_native_pixels_and_split_idat(native, height, mode):
    image = np.random.default_rng(12).integers(0, 65536, size=(height, 640), dtype=np.uint16)
    image[:, ::5] = 0
    image[:, 1::7] = 65535
    header, payload, end = _parts(image, mode)
    raw = header + b''.join(_chunk(b'IDAT', payload[i:i+8192]) for i in range(0, len(payload), 8192)) + end
    cv = cv2.imdecode(np.frombuffer(raw, 'u1'), cv2.IMREAD_UNCHANGED)
    for data in (raw, memoryview(raw), bytearray(raw), b'\0' * 12 + raw):
        pixels = native.try_png(data)
        assert pixels.dtype == np.uint16 and pixels.flags.c_contiguous
        assert np.array_equal(pixels, image) and np.array_equal(pixels, cv)
    with ThreadPoolExecutor(max_workers=4) as pool:
        assert all(np.array_equal(frame, image) for frame in pool.map(native.try_png, [raw] * 12))


def test_rejects_crc_errors_zlib_errors_trailing_bytes_and_unknown_layout(native):
    def flip(data):
        return data[:-1] + bytes([data[-1] ^ 1])

    image = np.arange(640 * 480, dtype=np.uint16).reshape(480, 640)
    header, data, end = _parts(image)
    idat = _chunk(b'IDAT', data)
    valid = header + idat + end
    _, other_filter, _ = _parts(image, 2)
    bad_header = struct.pack('>IIBBBBB', 640, 480, 16, 0, 0, 0, 1)
    for raw in (None, [], b'', valid[:16], valid[:-1], valid + b'x', flip(header) + idat + end,
                header + flip(idat) + end, header + idat + flip(end),
                header + _chunk(b'IDAT', flip(data)) + end,
                header + _chunk(b'IDAT', data + b'junk') + end,
                header + _chunk(b'IDAT', zlib.compress(b'short')) + end,
                header + b'\xff' * 4 + idat[4:] + end, header + _chunk(b'IDAT', other_filter) + end,
                header[:8] + _chunk(b'IHDR', bad_header) + idat + end, valid[:16] + b'\xff' * 8 + valid[24:],
                memoryview(valid)[::2], valid + bytes(1024 * 1024)):
        assert native.try_png(raw) is None
    assert np.array_equal(native.try_png(valid), image)


def test_bundle_reuses_native_pixels_and_falls_back_on_unsupported_filter(native, monkeypatch):
    from middleware.core.recording.video_bundle import decode_depth_16uc1

    monkeypatch.setattr(png, 'try_png', native.try_png)
    image = np.arange(640 * 400, dtype=np.uint16).reshape(400, 640)
    with patch.object(cv2, 'imdecode', wraps=cv2.imdecode) as fallback:
        for mode in (1, 2):
            header, data, end = _parts(image, mode)
            raw = b'\0' * 12 + header + _chunk(b'IDAT', data) + end
            pixels = decode_depth_16uc1(SimpleNamespace(data=memoryview(raw)), True)
            assert np.array_equal(pixels, image)
            assert fallback.call_count == mode - 1


def test_missing_disabled_or_incompatible_library_uses_fallback(monkeypatch):
    calls = []
    def missing(path):
        calls.append(path)
        raise OSError('libdeflate unavailable')

    monkeypatch.setattr(ctypes, 'CDLL', missing)
    monkeypatch.setenv('HC_NATIVE_EXT', '0')
    assert png._load() is None and not calls
    monkeypatch.setenv('HC_NATIVE_EXT', '1')
    assert png._load() is None
    assert calls == [str(Path(png.__file__).resolve().with_name('_depth_png16.so'))]
    monkeypatch.setattr(ctypes, 'CDLL', lambda path: object())
    assert png._load() is None
    monkeypatch.setattr(png, '_lib', None)
    assert png.try_png(b'anything') is None


def test_decoder_allocation_and_thread_exit(monkeypatch):
    image = np.zeros((400, 640), dtype=np.uint16)
    header, data, end = _parts(image)
    raw = header + _chunk(b'IDAT', data) + end
    freed = []
    class Fake:
        png16_free = staticmethod(freed.append)
        png16_new = staticmethod(lambda: None)
        png16_decode = staticmethod(lambda *args: 1)
    monkeypatch.setattr(png, '_lib', Fake)
    monkeypatch.setattr(png, '_local', threading.local())
    assert png.try_png(raw) is None
    assert not freed
    Fake.png16_new = staticmethod(lambda: 42)
    with ThreadPoolExecutor(max_workers=1) as pool:
        assert list(pool.map(png.try_png, [raw, raw])) == [None, None]
        assert not freed
    gc.collect()
    assert freed == [42]
