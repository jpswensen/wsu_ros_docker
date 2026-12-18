"""Helpers shared by the platform tests (import with `from wsu_helpers import ...`).

Kept out of conftest.py on purpose: several conftest.py files share the module name
`conftest`, so importing from one is ambiguous.
"""
import os
import signal
import subprocess
import time


class ProcessGroup:
    """Start subprocesses in their own process group and always kill them on teardown."""

    def __init__(self, tmp_path):
        self._procs = []
        self._tmp = tmp_path

    def start(self, argv, name=None, env=None):
        name = name or os.path.basename(argv[0])
        log = open(self._tmp / f"{name}.{len(self._procs)}.log", "wb")
        proc = subprocess.Popen(
            argv, stdout=log, stderr=subprocess.STDOUT, env=env or os.environ.copy(),
            start_new_session=True,
        )
        proc._wsu_log = log  # keep the handle alive
        proc._wsu_logpath = log.name
        self._procs.append(proc)
        return proc

    def log_tail(self, proc, n=40):
        proc._wsu_log.flush()
        with open(proc._wsu_logpath, "rb") as fh:
            return b"".join(fh.readlines()[-n:]).decode(errors="replace")

    def stop_all(self):
        for proc in reversed(self._procs):
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        deadline = time.time() + 10
        for proc in self._procs:
            while proc.poll() is None and time.time() < deadline:
                time.sleep(0.1)
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait()
            proc._wsu_log.close()


def spin_until(executor, predicate, timeout):
    """Spin `executor` until predicate() is true or `timeout` seconds passed."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.1)
        if predicate():
            return True
    return predicate()
