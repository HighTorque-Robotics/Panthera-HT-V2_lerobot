"""Run the V2 controller outside LeRobot to isolate native SDK failures."""

import json
import os
import socket
import subprocess
import sys
import threading
from contextlib import contextmanager
from pathlib import Path


class PantheraV2Error(RuntimeError):
    hardware_failure = True

    def __init__(self, message: str):
        super().__init__(message)
        self.hardware_health = {"status": "failed", "lastError": message}


def _python(explicit: str | None) -> Path:
    path = explicit or os.getenv("PANTHERA_V2_PYTHON")
    # Don't resolve symlinks: a venv's bin/python may point to a different prefix.
    python = Path(path).expanduser() if path else Path(sys.executable)
    if not python.is_file() or not os.access(python, os.X_OK):
        raise FileNotFoundError(f"Set PANTHERA_V2_PYTHON to the V2 Python executable (not found: {python})")
    return python.absolute()


def _root(explicit: str | None) -> Path:
    path = explicit or os.getenv("PANTHERA_V2_SDK_ROOT")
    root = Path(path).expanduser() if path else Path(__file__).resolve().parents[4] / "Panthera-HT-V2_SDK"
    if not (root / "panthera_python/scripts/Panthera_lib/__init__.py").is_file():
        raise FileNotFoundError(f"Set PANTHERA_V2_SDK_ROOT to Panthera-HT-V2_SDK (not found: {root})")
    return root.resolve()


class Bridge:
    """One single-writer SDK process per LeRobot device (one or two arms)."""

    worker = Path(__file__).with_name("_worker.py")

    def __init__(self, sdk_root: str | None, sdk_python: str | None, paths: dict[str, str]):
        root = _root(sdk_root) / "panthera_python"
        self.python = _python(sdk_python)
        self.setup = {
            "scripts": str(root / "scripts"),
            "paths": {
                side: str((root / Path(p).expanduser()).resolve(strict=True)) for side, p in paths.items()
            },
        }
        self._lock = threading.RLock()
        self._proc = None
        self._sock = None
        self.error = None
        # LeRobot needs the ordered feature schema before connect(). No native Robot is constructed.
        with self._session():
            self.info = self._request("inspect", **self.setup)
        self.names = [
            side + name + ".pos" for side, arm in self.info["arms"].items() for name in arm["names"]
        ]

    def _start(self):
        parent, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        with child:
            parent.settimeout(20)
            fd = child.fileno()
            try:
                self._proc = subprocess.Popen(
                    [str(self.python), "-IB", str(self.worker), str(fd)],
                    pass_fds=(fd,),
                    stdin=subprocess.DEVNULL,
                    stdout=sys.stderr,  # Native logs must not corrupt JSON / LeRobot stdout.
                    start_new_session=True,
                )
            except BaseException:
                parent.close()
                raise
        self._sock = parent
        self.error = None

    @contextmanager
    def _session(self):
        self._start()
        try:
            yield
        finally:
            self._close()

    def _close(self):
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        if self._proc is not None:
            try:
                self._proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait()
            self._proc = None

    def _request(self, op: str, **kwargs):
        if self._sock is None:
            raise PantheraV2Error(self.error or "Panthera V2 is disconnected")
        try:
            packet = json.dumps({"op": op, **kwargs}, allow_nan=False).encode()
            try:
                self._sock.sendall(packet)
            except BrokenPipeError:
                # A background control fault can queue its diagnostic and close before the next read.
                pass
            reply = self._sock.recv(65536)
            if not reply:
                raise ConnectionError("V2 worker exited; check the SDK and CAN connection")
            msg = json.loads(reply)
            if "error" in msg:
                raise PantheraV2Error(msg["error"])
            return msg["result"]
        except BaseException as exc:
            self.error = str(exc)
            self._close()
            if not isinstance(exc, Exception) or isinstance(exc, PantheraV2Error):
                raise
            raise PantheraV2Error(f"V2 {op} failed: {exc}") from exc

    @property
    def has_session(self):
        return self._sock is not None

    @property
    def connected(self):
        with self._lock:
            if self._proc is None:
                return False
            code = self._proc.poll()
            if code is not None:
                self.error = f"V2 worker exited unexpectedly (status {code})"
                return False
            return True

    def connect(self, leader: bool):
        with self._lock:
            if self.connected:
                raise RuntimeError("V2 device already connected")
            self._close()
            self._start()
            self._request("connect", **self.setup, expected=self.info, leader=leader)
            self._sock.settimeout(1)

    def request(self, op: str, **kwargs):
        with self._lock:
            return self._request(op, **kwargs)

    def disconnect(self):
        with self._lock:
            try:
                if self.connected:
                    self._request("close")
            finally:
                self._close()
