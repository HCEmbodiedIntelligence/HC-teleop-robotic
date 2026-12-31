"""Optional prebuilt 16-bit depth PNG decoder. All misses use the caller's existing decoder."""
import ctypes
import os
from pathlib import Path
import struct
import sys
import threading
import weakref

import numpy as np

_SIGNATURE = b'\x89PNG\r\n\x1a\n'
_MAX_PNG_BYTES = 1024 * 1024
_local = threading.local()


def _load():
    if sys.byteorder != 'little' or os.environ.get('HC_NATIVE_EXT', '1') == '0':
        return None
    try:
        lib = ctypes.CDLL(str(Path(__file__).resolve().with_name('_depth_png16.so')))
        lib.png16_new.argtypes = []
        lib.png16_new.restype = ctypes.c_void_p
        lib.png16_free.argtypes = [ctypes.c_void_p]
        lib.png16_free.restype = None
        lib.png16_decode.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t,
                                     ctypes.c_void_p, ctypes.c_size_t]
        lib.png16_decode.restype = ctypes.c_int
        return lib
    except (OSError, AttributeError):
        return None


_lib = _load()


class _Decoder:
    def __init__(self, lib):
        self.ptr = lib.png16_new()
        if self.ptr:
            # Keep the matching library alive until this thread releases its scratch buffers.
            # Never tear down an active daemon thread's decoder during interpreter exit.
            weakref.finalize(self, lib.png16_free, self.ptr).atexit = False


def try_png(data):
    """Return a contiguous native uint16 image or None for the OpenCV fallback."""
    if _lib is None:
        return None
    try:
        buf = memoryview(data).cast('B')
        if len(buf) > _MAX_PNG_BYTES + 12:
            return None
        # ctypes releases the GIL. Only immutable MCAP bytes may be borrowed across the call.
        if not isinstance(buf.obj, bytes):
            buf = memoryview(bytes(buf))
        # ROS compressedDepth has a 12-byte header. Plain PNG begins at offset zero.
        offset = bytes(buf[:20]).find(_SIGNATURE)
        if offset not in (0, 12) or not 57 <= len(buf) - offset <= _MAX_PNG_BYTES:
            return None
        width, height = struct.unpack_from('>II', buf, offset + 16)
        if width != 640 or height not in (400, 480):
            return None
        decoder = getattr(_local, 'decoder', None)
        if decoder is None:
            decoder = _Decoder(_lib)
            if not decoder.ptr:
                return None
            _local.decoder = decoder
        source = np.frombuffer(buf, dtype=np.uint8, offset=offset)
        output = np.empty((height, width), dtype=np.uint16)
        status = _lib.png16_decode(decoder.ptr, source.ctypes.data, source.size,
                                   output.ctypes.data, output.size)
        return output if status == 0 else None
    except (TypeError, ValueError, BufferError, struct.error, OverflowError, MemoryError, ctypes.ArgumentError):
        return None
