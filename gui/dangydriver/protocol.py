"""DangyDrv binary protocol (see docs/PROTOCOL.md).

Frame: AA 55 | LEN | CMD | SEQ | PAYLOAD | CRC16 (lo, hi)
CRC16-CCITT-FALSE over LEN, CMD, SEQ, PAYLOAD.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Callable, Optional

SYNC1, SYNC2 = 0xAA, 0x55
MAX_PAYLOAD = 240

# ---- commands ----
PING = 0x01
GET_STATUS = 0x02
ENABLE = 0x03
DISABLE = 0x04
BRAKE = 0x05
CLEAR = 0x06
SET_MODE = 0x07
SET_TARGET = 0x08
SET_MODE_TARGET = 0x09
STREAM = 0x0A
HEARTBEAT = 0x0B
ZERO = 0x0C
PARAM_GET = 0x10
PARAM_SET = 0x11
PARAM_COUNT = 0x12
PARAM_INFO = 0x13
SAVE = 0x14
DEFAULTS = 0x15
REBOOT = 0x16
CAL_BEGIN = 0x20
CAL_END = 0x21
CAL_STEP = 0x22
CAL_MOVE = 0x23
CAL_STATUS = 0x24
CAL_READ = 0x25
TELEMETRY = 0x7F

ERRORS = ["OK", "UNKNOWN_CMD", "BAD_ARG", "BAD_STATE", "NO_GAINS",
          "CALIB_GUI_ONLY", "FLASH", "FAULT_ACTIVE", "BUSY", "RANGE"]

STATES = ["BOOT", "IDLE", "RUN", "BRAKE", "CALIB", "FAULT"]
MODES = ["OPEN", "CUR", "VEL", "POS"]
MODE_UNITS = ["%", "A", "rpm", "°"]

FAULTS = [
    (0x0001, "OC_PEAK", "Instantaneous overcurrent"),
    (0x0002, "I2T", "Sustained overcurrent (I²t)"),
    (0x0004, "STALL", "Shaft stalled"),
    (0x0008, "ENC_DIR", "Encoder opposes command"),
    (0x0010, "TIMEOUT", "Host command timeout"),
    (0x0020, "ADC_OFFSET", "Abnormal ADC offset"),
    (0x0040, "CALIB_FAIL", "Auto-PID failed"),
    (0x0080, "INTERNAL", "Internal error"),
]


def fault_names(bits: int) -> list[str]:
    return [name for mask, name, _ in FAULTS if bits & mask]


def fault_descriptions(bits: int) -> list[str]:
    return [f"{name}: {desc}" for mask, name, desc in FAULTS if bits & mask]


def crc16(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(cmd: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = bytes([len(payload), cmd & 0xFF, seq & 0xFF]) + payload
    c = crc16(body)
    return bytes([SYNC1, SYNC2]) + body + bytes([c & 0xFF, c >> 8])


class FrameParser:
    """Extracts binary frames from a byte stream. Bytes outside frames (text) go to on_text."""

    def __init__(self, on_frame: Callable[[int, int, bytes], None],
                 on_text: Optional[Callable[[bytes], None]] = None):
        self.on_frame = on_frame
        self.on_text = on_text
        self.buf = bytearray()

    def feed(self, data: bytes) -> None:
        self.buf += data
        b = self.buf
        while b:
            i = b.find(SYNC1)
            if i < 0:
                self._text(bytes(b))
                b.clear()
                return
            if i > 0:
                self._text(bytes(b[:i]))
                del b[:i]
            if len(b) < 2:
                return
            if b[1] != SYNC2:
                self._text(bytes(b[:1]))
                del b[:1]
                continue
            if len(b) < 3:
                return
            ln = b[2]
            if ln > MAX_PAYLOAD:
                del b[:1]
                continue
            total = ln + 7
            if len(b) < total:
                return
            body = bytes(b[2:5 + ln])
            crc = b[5 + ln] | (b[6 + ln] << 8)
            if crc16(body) == crc:
                self.on_frame(body[1], body[2], body[3:])
                del b[:total]
            else:
                del b[:1]

    def _text(self, data: bytes) -> None:
        if self.on_text and data:
            self.on_text(data)


# ---- data structures ----
TELEM_FMT = "<IBBHffffffB"
TELEM_SIZE = struct.calcsize(TELEM_FMT)          # 33
CAL_SAMPLE_FMT = "<ihhh"
CAL_SAMPLE_SIZE = struct.calcsize(CAL_SAMPLE_FMT)  # 10


@dataclass
class Telemetry:
    ms: int
    state: int
    mode: int
    faults: int
    pos_deg: float
    vel_rpm: float
    current_a: float
    duty: float
    target: float
    pos_ref_deg: float
    flags: int

    @property
    def state_name(self) -> str:
        return STATES[self.state] if self.state < len(STATES) else "?"

    @property
    def mode_name(self) -> str:
        return MODES[self.mode] if self.mode < len(MODES) else "?"

    @property
    def in_position(self) -> bool:
        return bool(self.flags & 1)

    @property
    def tuned(self) -> bool:
        return bool(self.flags & 2)

    @property
    def calib_busy(self) -> bool:
        return bool(self.flags & 4)

    @classmethod
    def unpack(cls, data: bytes) -> "Telemetry":
        return cls(*struct.unpack(TELEM_FMT, data[:TELEM_SIZE]))


@dataclass
class CalStatus:
    busy: bool
    n: int
    sample_ms: int
    pos_deg: float
    pos_counts: int

    @classmethod
    def unpack(cls, data: bytes) -> "CalStatus":
        busy, n, sms, pos, pc = struct.unpack("<BHBfi", data[:12])
        return cls(bool(busy), n, sms, pos, pc)


@dataclass
class ParamInfo:
    pid: int
    name: str
    value: float
    vmin: float
    vmax: float


class DeviceError(Exception):
    def __init__(self, cmd: int, code: int):
        self.cmd = cmd
        self.code = code
        name = ERRORS[code] if code < len(ERRORS) else f"E{code}"
        super().__init__(f"command 0x{cmd:02X} error {name}")
        self.name = name
