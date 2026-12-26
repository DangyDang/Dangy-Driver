"""Device class: sends commands / receives replies + telemetry from the driver (Qt-independent)."""
from __future__ import annotations

import struct
import threading
import time
from typing import Callable, Optional

from . import protocol as P
from .transport import Transport


class Device:
    def __init__(self) -> None:
        self.transport: Optional[Transport] = None
        self.on_telemetry: Callable[[P.Telemetry], None] = lambda t: None
        self.on_text_line: Callable[[str], None] = lambda s: None
        self.on_disconnected: Callable[[str], None] = lambda r: None

        self._req_lock = threading.Lock()
        self._resp_event = threading.Event()
        self._wait_cmd = -1
        self._wait_seq = -1
        self._resp: Optional[tuple[int, bytes]] = None
        self._seq = 0
        self._text_buf = bytearray()
        self._resp_parser = P.FrameParser(self._on_frame, self._on_text_bytes)
        self._telem_parser = P.FrameParser(self._on_frame, None)

        self.version = ""
        self.params: list[P.ParamInfo] = []
        self.param_ids: dict[str, int] = {}
        self.last_telemetry: Optional[P.Telemetry] = None

    # ---------------- connection ----------------
    @property
    def connected(self) -> bool:
        return self.transport is not None

    def connect(self, transport: Transport) -> None:
        self.disconnect()
        transport.on_bin = self._on_bin
        transport.on_text = self._on_text_bytes
        transport.on_closed = self._on_closed
        transport.open()
        self.transport = transport
        self._resp_parser = P.FrameParser(self._on_frame, None if transport.splits_text else self._on_text_bytes)
        self._telem_parser = P.FrameParser(self._on_frame, None)
        try:
            maj, mi, pa, hw = self.request(P.PING, timeout=0.6, retries=3)[:4]
            self.version = f"{maj}.{mi}.{pa}"
            self.hw_rev = hw
            self.load_params()
        except Exception:
            self.disconnect()
            raise

    def disconnect(self) -> None:
        t = self.transport
        self.transport = None
        if t:
            try:
                t.close()
            except Exception:
                pass

    def _on_closed(self, reason: str) -> None:
        self.transport = None
        self.on_disconnected(reason)

    # ---------------- receive ----------------
    def _on_bin(self, stream: str, data: bytes) -> None:
        (self._telem_parser if stream == "telem" else self._resp_parser).feed(data)

    def _on_text_bytes(self, data: bytes) -> None:
        self._text_buf += data
        while b"\n" in self._text_buf:
            line, _, rest = bytes(self._text_buf).partition(b"\n")
            self._text_buf = bytearray(rest)
            s = line.decode("ascii", "replace").strip()
            if s:
                self.on_text_line(s)

    def _on_frame(self, cmd: int, seq: int, payload: bytes) -> None:
        if cmd == P.TELEMETRY:
            if len(payload) >= P.TELEM_SIZE:
                t = P.Telemetry.unpack(payload)
                self.last_telemetry = t
                self.on_telemetry(t)
            return
        if cmd == (self._wait_cmd | 0x80) and seq == self._wait_seq:
            self._resp = (payload[0] if payload else 0, payload[1:])
            self._resp_event.set()

    # ---------------- send commands ----------------
    def request(self, cmd: int, payload: bytes = b"", timeout: float = 0.4,
                retries: int = 2, check: bool = True) -> bytes:
        if not self.transport:
            raise ConnectionError("not connected")
        with self._req_lock:
            for _ in range(retries + 1):
                self._seq = (self._seq % 255) + 1
                self._wait_cmd, self._wait_seq = cmd, self._seq
                self._resp = None
                self._resp_event.clear()
                t = self.transport
                if not t:
                    raise ConnectionError("connection lost")
                t.send_bin(P.build_frame(cmd, self._seq, payload))
                if self._resp_event.wait(timeout):
                    code, data = self._resp
                    self._wait_cmd = -1
                    if check and code != 0:
                        raise P.DeviceError(cmd, code)
                    return data
            self._wait_cmd = -1
            raise TimeoutError(f"no reply to command 0x{cmd:02X}")

    def send_text(self, line: str) -> None:
        if not self.transport:
            raise ConnectionError("not connected")
        self.transport.send_text(line)

    # ---------------- high-level commands ----------------
    def status(self) -> P.Telemetry:
        return P.Telemetry.unpack(self.request(P.GET_STATUS))

    def enable(self) -> None:  self.request(P.ENABLE)
    def disable(self) -> None: self.request(P.DISABLE)
    def brake(self) -> None:   self.request(P.BRAKE)
    def clear(self) -> None:   self.request(P.CLEAR)
    def zero(self) -> None:    self.request(P.ZERO)
    def heartbeat(self) -> None: self.request(P.HEARTBEAT)

    def set_mode(self, mode: int) -> None:
        self.request(P.SET_MODE, bytes([mode]))

    def set_target(self, value: float) -> None:
        self.request(P.SET_TARGET, struct.pack("<f", value))

    def set_mode_target(self, mode: int, value: float) -> None:
        self.request(P.SET_MODE_TARGET, struct.pack("<Bf", mode, value))

    def stream(self, hz: int) -> None:
        self.request(P.STREAM, struct.pack("<H", hz))

    def save(self) -> None:
        self.request(P.SAVE, timeout=1.5)

    def defaults(self) -> None:
        self.request(P.DEFAULTS)
        self.load_params()

    def reboot(self) -> None:
        self.request(P.REBOOT, retries=0)

    # ---- parameters ----
    def load_params(self) -> list[P.ParamInfo]:
        n = self.request(P.PARAM_COUNT)[0]
        out = []
        for i in range(n):
            d = self.request(P.PARAM_INFO, bytes([i]))
            pid, val, vmin, vmax = struct.unpack("<Bfff", d[:13])
            out.append(P.ParamInfo(pid, d[13:].decode("ascii", "replace"), val, vmin, vmax))
        self.params = out
        self.param_ids = {p.name: p.pid for p in out}
        return out

    def pid_of(self, name: str) -> int:
        return self.param_ids[name]

    def param_get(self, name_or_id) -> float:
        pid = self.pid_of(name_or_id) if isinstance(name_or_id, str) else name_or_id
        d = self.request(P.PARAM_GET, bytes([pid]))
        return struct.unpack("<f", d[1:5])[0]

    def param_set(self, name_or_id, value: float) -> float:
        pid = self.pid_of(name_or_id) if isinstance(name_or_id, str) else name_or_id
        d = self.request(P.PARAM_SET, struct.pack("<Bf", pid, value))
        v = struct.unpack("<f", d[1:5])[0]
        for p in self.params:
            if p.pid == pid:
                p.value = v
        return v

    # ---- auto-PID ----
    def cal_begin(self) -> None:
        self.request(P.CAL_BEGIN)

    def cal_end(self, result: int) -> None:
        self.request(P.CAL_END, bytes([result]), timeout=1.5, retries=0)

    def cal_step(self, duty: float, dur_ms: int, sample_ms: int = 2, append: bool = False) -> None:
        self.request(P.CAL_STEP, struct.pack("<fHBB", duty, dur_ms, sample_ms, 1 if append else 0), timeout=0.8, retries=0)

    def cal_move(self, deg: float, dur_ms: int, sample_ms: int = 5, append: bool = False) -> None:
        self.request(P.CAL_MOVE, struct.pack("<fHBB", deg, dur_ms, sample_ms, 1 if append else 0), timeout=0.8, retries=0)

    def cal_status(self) -> P.CalStatus:
        return P.CalStatus.unpack(self.request(P.CAL_STATUS))

    def cal_wait(self, poll: float = 0.1, timeout: float = 30.0,
                 stop: Optional[threading.Event] = None) -> P.CalStatus:
        t0 = time.monotonic()
        while True:
            st = self.cal_status()           # also keeps CALIB from being aborted by silence
            if not st.busy:
                return st
            if stop is not None and stop.is_set():
                raise InterruptedError("cancelled by user")
            if time.monotonic() - t0 > timeout:
                raise TimeoutError("CALIB: timed out")
            time.sleep(poll)

    def cal_read_all(self) -> list[tuple[int, int, int, int]]:
        n = self.cal_status().n
        out: list[tuple[int, int, int, int]] = []
        while len(out) < n:
            d = self.request(P.CAL_READ, struct.pack("<HB", len(out), 20))
            cnt = d[2]
            if cnt == 0:
                break
            for k in range(cnt):
                off = 3 + k * P.CAL_SAMPLE_SIZE
                out.append(struct.unpack(P.CAL_SAMPLE_FMT, d[off:off + P.CAL_SAMPLE_SIZE]))
        return out
