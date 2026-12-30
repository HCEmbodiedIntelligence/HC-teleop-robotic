"""Serialize Fast RTPS participant creation across Linux camera and recording workers."""

from contextlib import contextmanager
import errno
import fcntl
import os
import stat
import tempfile


_LOCK_PATH = "/tmp/hc_fastrtps_participant.lock"


def _publish_lock_file():
    # Set permissions before publishing, even under a restrictive umask. link()
    # never replaces another creator's inode or changes an existing lock's mode.
    with tempfile.NamedTemporaryFile(dir=os.path.dirname(_LOCK_PATH)) as new:
        os.fchmod(new.fileno(), 0o644)
        try:
            os.link(new.name, _LOCK_PATH)
        except FileExistsError:
            pass  # Another worker won; open the shared path below.


def _open_lock_file():
    # Pin the inode without opening a device/FIFO or following a symlink.
    flags = os.O_PATH | os.O_NOFOLLOW
    try:
        pinned = os.open(_LOCK_PATH, flags)
    except FileNotFoundError:
        _publish_lock_file()
        pinned = os.open(_LOCK_PATH, flags)
    try:
        if not stat.S_ISREG(os.fstat(pinned).st_mode):
            raise OSError(errno.EINVAL, "Expected a regular participant lock file", _LOCK_PATH)
        # Linux flock(LOCK_EX) only requires read access on a local filesystem.
        try:
            return os.open(f"/proc/self/fd/{pinned}", os.O_RDONLY)
        except PermissionError as exc:
            # An unreadable legacy lock may be live. Never replace or bypass it.
            raise PermissionError(exc.errno, "Cannot read shared participant lock", _LOCK_PATH) from exc
    finally:
        os.close(pinned)


@contextmanager
def participant_lock():
    fd = _open_lock_file()
    try:
        fcntl.flock(fd, fcntl.LOCK_EX)
        if not os.path.samestat(os.fstat(fd), os.stat(_LOCK_PATH, follow_symlinks=False)):
            raise OSError(errno.ESTALE, "Participant lock changed while waiting", _LOCK_PATH)
        yield
    finally:
        os.close(fd)
