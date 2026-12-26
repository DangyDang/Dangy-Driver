"""Physical connection: UART (pyserial) or CAN (python-can).

Each transport runs a reader thread and invokes callbacks:
    on_bin(stream, data)   -- binary byte stream (stream: "resp" or "telem")
    on_text(data)          -- text bytes
UART merges everything into one stream; the Device splits it with FrameParser.
"""
from __future__ import annotations

import threading
import time
from typing import Callable, Optional

CANID_BIN_RX = 0x100      # host -> driver (binary)
CANID_BIN_TX = 0x180      # driver -> host (replies)
CANID_TELEM = 0x200       # driver -> host (telemetry)
CANID_TXT_RX = 0x280      # host -> driver (text)
CANID_TXT_TX = 0x300      # driver -> host (text)
CANID_HEARTBEAT = 0x700


class Transport:
    name = "?"

    def __init__(self) -> None:
        self.on_bin: Callable[[str, bytes], None] = lambda s, d: None
        self.on_text: Callable[[bytes], None] = lambda d: None
        self.on_closed: Callable[[str], None] = lambda reason: None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def open(self) -> None:
        raise NotImplementedError

    def close(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive() and threading.current_thread() is not self._thread:
            self._thread.join(timeout=1.0)

    def send_bin(self, data: bytes) -> None:
        raise NotImplementedError

    def send_text(self, line: str) -> None:
        raise NotImplementedError

    @property
    def splits_text(self) -> bool:
        """True if the transport already separates text from the binary stream (CAN)."""
        return False


class SerialTransport(Transport):
    name = "UART"

    def __init__(self, port: str, baud: int = 115200) -> None:
        super().__init__()
        self.port = port
        self.baud = baud
        self.ser = None
        self._wlock = threading.Lock()

    def open(self) -> None:
        import serial
        self.ser = serial.Serial(self.port, self.baud, timeout=0.02)
        self.ser.reset_input_buffer()
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="uart-rx")
        self._thread.start()

    def _run(self) -> None:
        reason = "closed"
        try:
            while not self._stop.is_set():
                data = self.ser.read(4096)
                if data:
                    self.on_bin("resp", data)
        except Exception as e:  # cable unplugged, port closed...
            reason = str(e)
        finally:
            if not self._stop.is_set():
                self.on_closed(reason)

    def close(self) -> None:
        super().close()
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def send_bin(self, data: bytes) -> None:
        with self._wlock:
            if self.ser:
                self.ser.write(data)

    def send_text(self, line: str) -> None:
        self.send_bin((line.strip() + "\n").encode("ascii", "replace"))


class TcpTransport(Transport):
    """TCP, used for the RTT channel over ST-Link: run `make rtt` (OpenOCD opens localhost:9090)."""

    name = "RTT"

    def __init__(self, host: str = "localhost", port: int = 9090) -> None:
        super().__init__()
        self.host = host
        self.port = port
        self.sock = None
        self._wlock = threading.Lock()

    def open(self) -> None:
        import socket
        self.sock = socket.create_connection((self.host, self.port), timeout=2.0)
        self.sock.settimeout(0.05)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="tcp-rx")
        self._thread.start()

    def _run(self) -> None:
        import socket
        reason = "closed"
        try:
            while not self._stop.is_set():
                try:
                    data = self.sock.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    reason = "OpenOCD closed the connection"
                    break
                self.on_bin("resp", data)
        except Exception as e:
            reason = str(e)
        finally:
            if not self._stop.is_set():
                self.on_closed(reason)

    def close(self) -> None:
        super().close()
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def send_bin(self, data: bytes) -> None:
        with self._wlock:
            if self.sock:
                self.sock.sendall(data)

    def send_text(self, line: str) -> None:
        self.send_bin((line.strip() + "\n").encode("ascii", "replace"))


def parse_tcp(addr: str):
    """'localhost:9090', 'rtt://127.0.0.1:9090', 'localhost:9090 (RTT ST-Link)' -> (host, port) or None."""
    a = addr.strip().split(" ")[0]
    for pre in ("rtt://", "tcp://"):
        if a.startswith(pre):
            a = a[len(pre):]
    if ":" not in a or a.startswith("/") or a.upper().startswith("COM"):
        return None
    host, _, port = a.rpartition(":")
    return (host or "localhost", int(port)) if port.isdigit() else None


class CanTransport(Transport):
    """CAN via python-can, e.g. interface='slcan', channel='COM5' / 'pcan', 'PCAN_USBBUS1' /
    'socketcan', 'can0'. Not yet tested with a real adapter."""

    name = "CAN"

    def __init__(self, interface: str, channel: str, bitrate: int = 500000, node: int = 1) -> None:
        super().__init__()
        self.interface = interface
        self.channel = channel
        self.bitrate = bitrate
        self.node = node
        self.bus = None
        self._wlock = threading.Lock()

    @property
    def splits_text(self) -> bool:
        return True

    def open(self) -> None:
        import can
        self.bus = can.Bus(interface=self.interface, channel=self.channel, bitrate=self.bitrate)
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="can-rx")
        self._thread.start()

    def _run(self) -> None:
        reason = "closed"
        try:
            while not self._stop.is_set():
                msg = self.bus.recv(0.05)
                if msg is None or msg.is_extended_id:
                    continue
                aid = msg.arbitration_id
                data = bytes(msg.data)
                if aid == CANID_BIN_TX + self.node:
                    self.on_bin("resp", data)
                elif aid == CANID_TELEM + self.node:
                    self.on_bin("telem", data)
                elif aid == CANID_TXT_TX + self.node:
                    self.on_text(data)
        except Exception as e:
            reason = str(e)
        finally:
            if not self._stop.is_set():
                self.on_closed(reason)

    def close(self) -> None:
        super().close()
        if self.bus:
            try:
                self.bus.shutdown()
            except Exception:
                pass
            self.bus = None

    def _send_chunks(self, base: int, data: bytes) -> None:
        import can
        with self._wlock:
            for i in range(0, len(data), 8):
                msg = can.Message(arbitration_id=base + self.node, data=data[i:i + 8], is_extended_id=False)
                for _ in range(50):
                    try:
                        self.bus.send(msg, timeout=0.05)
                        break
                    except can.CanError:
                        time.sleep(0.002)

    def send_bin(self, data: bytes) -> None:
        self._send_chunks(CANID_BIN_RX, data)

    def send_text(self, line: str) -> None:
        self._send_chunks(CANID_TXT_RX, (line.strip() + "\n").encode("ascii", "replace"))


def list_serial_ports() -> list[str]:
    try:
        from serial.tools import list_ports
        ports = [p.device for p in list_ports.comports()]
    except Exception:
        ports = []
    import glob
    for extra in glob.glob("/tmp/dangydrv_tty*"):     # virtual port of the simulator
        if extra not in ports:
            ports.append(extra)
    ports.append("localhost:9090 (RTT ST-Link)")      # make rtt
    return ports
