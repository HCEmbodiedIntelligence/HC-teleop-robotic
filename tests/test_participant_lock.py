"""Linux-only worker initialization, without ROS or the host's live lock."""

import errno
import fcntl
import os
import stat

import pytest

from middleware.core.recording import participant_lock as locks


@pytest.fixture
def lock_file(tmp_path, monkeypatch):
    path = tmp_path / "hc_fastrtps_participant.lock"
    monkeypatch.setattr(locks, "_LOCK_PATH", str(path))
    return path


def test_read_only_existing_lock_is_exclusive_and_released_on_error(lock_file, monkeypatch):
    lock_file.write_bytes(b"legacy")
    lock_file.chmod(0o444)
    before = lock_file.stat()
    flock = fcntl.flock

    def check_fd(fd, operation):
        # Even privileged CI users must not accidentally require write access.
        assert fcntl.fcntl(fd, fcntl.F_GETFL) & os.O_ACCMODE == os.O_RDONLY
        return flock(fd, operation)

    monkeypatch.setattr(fcntl, "flock", check_fd)
    with lock_file.open("rb") as peer:
        with pytest.raises(RuntimeError, match="init failed"):
            with locks.participant_lock():
                with pytest.raises(BlockingIOError):
                    flock(peer, fcntl.LOCK_SH | fcntl.LOCK_NB)
                raise RuntimeError("init failed")
        flock(peer, fcntl.LOCK_EX | fcntl.LOCK_NB)
    assert os.path.samestat(before, lock_file.stat())
    assert stat.S_IMODE(lock_file.stat().st_mode) == 0o444
    assert lock_file.read_bytes() == b"legacy"


def test_strict_umask_still_publishes_a_shared_lock(lock_file):
    previous = os.umask(0o777)
    try:
        with locks.participant_lock():
            assert stat.S_IMODE(lock_file.stat().st_mode) == 0o644
    finally:
        os.umask(previous)
    # Older workers opening the same path for append must still contend.
    with locks.participant_lock(), lock_file.open("a+") as peer:
        with pytest.raises(BlockingIOError):
            fcntl.flock(peer, fcntl.LOCK_EX | fcntl.LOCK_NB)
    assert list(lock_file.parent.iterdir()) == [lock_file]


def test_losing_creator_locks_the_winners_inode(lock_file, monkeypatch):
    link = os.link

    def race(source, destination):
        lock_file.write_bytes(b"winner")
        return link(source, destination)

    monkeypatch.setattr(os, "link", race)
    with locks.participant_lock(), lock_file.open("rb") as peer:
        assert peer.read() == b"winner"
        with pytest.raises(BlockingIOError):
            fcntl.flock(peer, fcntl.LOCK_EX | fcntl.LOCK_NB)
    assert list(lock_file.parent.iterdir()) == [lock_file]


@pytest.mark.parametrize("kind", ["symlink", "fifo", "directory"])
def test_rejects_non_regular_files(lock_file, kind):
    if kind == "symlink":
        target = lock_file.with_name("other")
        target.touch()
        lock_file.symlink_to(target)
    elif kind == "fifo":
        os.mkfifo(lock_file)
    else:
        lock_file.mkdir()
    with pytest.raises(OSError) as error, locks.participant_lock():
        pytest.fail("must not initialize ROS without a regular lock")
    assert error.value.errno == errno.EINVAL
    assert lock_file.lstat()


def test_unreadable_lock_fails_closed(lock_file, monkeypatch):
    lock_file.touch()
    before = lock_file.stat()
    real_open = os.open

    def deny_read(path, flags, *args, **kwargs):
        if not flags & os.O_PATH:
            raise PermissionError(errno.EACCES, "denied", path)
        return real_open(path, flags, *args, **kwargs)

    monkeypatch.setattr(os, "open", deny_read)
    with pytest.raises(PermissionError) as error, locks.participant_lock():
        pytest.fail("must not fall back to an unshared lock")
    assert error.value.filename == str(lock_file)
    assert os.path.samestat(before, lock_file.stat())
