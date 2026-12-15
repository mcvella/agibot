"""Keeps a native library from flooding the module's stdout with one repeated line.

viam-server logs every line a module prints. The X2's DDS library prints a warning for each piece
of a large message from a publisher it has not discovered, thousands of lines a second on a running
robot. Writing those down kept the machine's logging busy and pushed real lines out of the cloud logs.

The library writes to file descriptor 1 from C++, so Python's logging can't filter it. We put a
pipe in the way instead: everything written to stdout, by Python or by a library, goes through a
thread that lets the first few lines of each kind through and counts the rest.

That thread has to keep up with the flood. The library prints from a logging thread of its own and
queues lines for it without limit: when the pipe is full that thread waits, and the queue grows. On
one X2 the flood came faster than one 64 KiB read every 50 ms could carry, and the module grew by
about 110 MB a minute until the machine ran short of memory.
"""

import fcntl
import os
import select
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

# Linux lets a pipe hold up to /proc/sys/fs/pipe-max-size, 1 MiB unless raised, instead of 64 KiB.
PIPE_SIZE = 1 << 20
_SMALL_PIPE = 65536
_F_SETPIPE_SZ = getattr(fcntl, "F_SETPIPE_SZ", 1031)
_F_GETPIPE_SZ = getattr(fcntl, "F_GETPIPE_SZ", 1032)

# How long the reader lets lines gather in a pipe of PIPE_SIZE before it takes them.
PAUSE_S = 0.05

# Digits are what differ between two lines that say the same thing: a time, a process id, a
# counter. Taking them out is done by the C code behind str.translate, since this runs for every
# line of a flood. A regular expression here held the interpreter for a tenth of the time it was
# held at all.
_NO_DIGITS = {ord(d): None for d in "0123456789"}


class LineLimiter:
    """Lets ``burst`` lines of each kind through per ``window`` seconds and counts the rest.

    Two lines are of the same kind when they are equal once their digits are taken out. Each
    window that held lines back ends with one line saying how many.
    """

    # past this many kinds we stop tracking new ones and pass their lines through, so a library
    # that never repeats itself can't grow the table without bound
    MAX_KINDS = 512

    def __init__(self, burst: int = 3, window: float = 60.0):
        self.burst = burst
        self.window = window
        # kind -> (start of its window, lines seen in it, the last line held back)
        self._kinds: Dict[str, Tuple[float, int, str]] = {}

    def feed(self, line: str, now: float) -> List[str]:
        """The lines to print for ``line`` arriving at ``now``: none, the line, or a count and the line."""
        kind = line.translate(_NO_DIGITS)
        entry = self._kinds.get(kind)
        if entry is None:
            if len(self._kinds) >= self.MAX_KINDS:
                return [line]
            self._kinds[kind] = (now, 1, "")
            return [line]
        start, seen, held = entry
        if now - start >= self.window:
            out = self._summary(seen, held)
            self._kinds[kind] = (now, 1, "")
            return out + [line]
        self._kinds[kind] = (start, seen + 1, line if seen >= self.burst else held)
        return [line] if seen < self.burst else []

    def flush(self, now: float) -> List[str]:
        """Counts for the windows that have ended, so a flood that stops still gets its last count."""
        out: List[str] = []
        for kind, (start, seen, held) in list(self._kinds.items()):
            if now - start >= self.window:
                out += self._summary(seen, held)
                del self._kinds[kind]
        return out

    def _summary(self, seen: int, held: str) -> List[str]:
        if seen <= self.burst:
            return []
        return [f"held back {seen - self.burst} more lines like this one in {self.window:.0f}s: {held}"]


def pipe_size(fd: int) -> int:
    """How many bytes the pipe behind ``fd`` holds."""
    if sys.platform.startswith("linux"):
        try:
            return fcntl.fcntl(fd, _F_GETPIPE_SZ)
        except OSError:
            pass
    return _SMALL_PIPE


def grow_pipe(fd: int, size: int = PIPE_SIZE) -> int:
    """Have the pipe behind ``fd`` hold ``size`` bytes where the system allows it; returns what it holds."""
    if sys.platform.startswith("linux"):
        try:
            fcntl.fcntl(fd, _F_SETPIPE_SZ, size)
        except OSError:
            pass  # past pipe-max-size, or past this user's share of pipe memory: the caller sees the size
    return pipe_size(fd)


def forward_limited(read_fd: int, write_fd: int, limiter: Optional[LineLimiter] = None) -> None:
    """Copy lines from ``read_fd`` to ``write_fd`` through a limiter until ``read_fd`` closes."""
    limiter = limiter or LineLimiter()
    capacity = pipe_size(read_fd)
    # In a flood a line arrives every fraction of a millisecond. Waking for each one means taking
    # the interpreter from the threads that serve requests that often, so we let lines gather and
    # take them together. That is only safe while the pipe holds what arrives in the meantime: a
    # full pipe makes the writer wait, and the DDS library's queue grow. A 1 MiB pipe holds 50 ms
    # of 20 MB/s; a pipe that could not be grown gets a pause as much shorter as it is smaller.
    pause = PAUSE_S * min(1.0, capacity / PIPE_SIZE)
    pending = b""

    def emit(lines: List[str]) -> None:
        if lines:
            os.write(write_fd, ("\n".join(lines) + "\n").encode("utf-8", "replace"))

    while True:
        # the timeout is what gets a count printed after a flood has stopped
        ready, _, _ = select.select([read_fd], [], [], 5.0)
        chunk = b""
        if ready:
            time.sleep(pause)
            # a read from a pipe returns all it holds, up to the size asked for
            chunk = os.read(read_fd, capacity)
            if not chunk:
                break
        now = time.monotonic()
        pending += chunk
        *lines, pending = pending.split(b"\n")
        for raw in lines:
            emit(limiter.feed(raw.decode("utf-8", "replace"), now))
        emit(limiter.flush(now))
    if pending:
        emit(limiter.feed(pending.decode("utf-8", "replace"), time.monotonic()))


_started = False
_lock = threading.Lock()
# What the pipe in front of stdout holds, once limit_stdout has made it: less than PIPE_SIZE where
# Linux wouldn't grow it. The reader then wakes more often to keep up.
pipe_bytes = 0


def limit_stdout() -> bool:
    """Route this process's stdout through a limiter, once. Returns whether it did.

    Set ``AIMDK_STDOUT=all`` on the module to leave stdout alone, for when the repeated lines are
    the thing being looked at.
    """
    global _started, pipe_bytes
    with _lock:
        if _started or os.environ.get("AIMDK_STDOUT", "").lower() == "all":
            return False
        real = os.dup(1)
        read_fd, write_fd = os.pipe()
        pipe_bytes = grow_pipe(write_fd)
        os.dup2(write_fd, 1)
        os.close(write_fd)

        def run() -> None:
            try:
                forward_limited(read_fd, real)
            finally:
                # with nobody reading the pipe, whoever prints next would block once it filled
                os.dup2(real, 1)

        # a daemon, since nothing closes fd 1 while the process lives
        threading.Thread(target=run, name="stdout-limit", daemon=True).start()
        _started = True
        return True
