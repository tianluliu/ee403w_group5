"""Byte transports between the Pi-side bridge and the Arduino.

The physical serial transport and loopback both deliver raw bytes to MotorBridge.

``LoopbackTransport`` carries fault-injection switches so failure handling can be tested
without hardware: disconnects, dropped requests, dropped/corrupted replies, line noise and
fragmented reads.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import List, Optional

from .clock import Clock, SystemClock


class TransportError(Exception):
    """The byte channel itself failed (closed, unplugged, I/O error)."""


class Transport(ABC):
    @property
    @abstractmethod
    def is_simulated(self) -> bool:
        """True for in-memory test doubles; False for anything that can reach hardware."""

    @abstractmethod
    def write(self, data: bytes) -> None:
        """Send bytes. Raises TransportError on failure."""

    @abstractmethod
    def read(self) -> bytes:
        """Return whatever bytes are available now (possibly none). Never blocks."""

    @abstractmethod
    def close(self) -> None:
        """Release the channel. Must be safe to call more than once."""


class SerialTransport(Transport):
    """One exclusive 115200 8N1 session. The owner closes through MotorBridge."""

    def __init__(self, device: str, *, baud: int = 115200, clock: Clock | None = None,
                 serial_factory=None) -> None:
        if not device or baud != 115200:
            raise ValueError("Uno serial requires a device path and 115200 baud")
        if serial_factory is None:
            try:
                from serial import Serial
            except ImportError as exc:
                raise TransportError("install python3-serial on the Pi") from exc
            serial_factory = Serial
        self._port = None
        try:
            self._port = serial_factory(
                port=device, baudrate=baud, bytesize=8, parity="N", stopbits=1,
                timeout=0, write_timeout=0.15, exclusive=True,
            )
            # Opening the Uno's USB serial often resets it via DTR.
            (clock or SystemClock()).sleep_ms(2000)
            self._port.reset_input_buffer()
        except BaseException as exc:
            self.close()
            if isinstance(exc, (OSError, ValueError)):
                raise TransportError(f"opening {device}: {exc}") from exc
            raise

    @property
    def is_simulated(self) -> bool:
        return False

    def _open_port(self):
        if self._port is None:
            raise TransportError("serial transport is closed")
        return self._port

    def write(self, data: bytes) -> None:
        port = self._open_port()
        try:
            if port.write(data) != len(data):
                raise TransportError("incomplete serial write")
        except OSError as exc:
            raise TransportError(f"serial write: {exc}") from exc

    def read(self) -> bytes:
        port = self._open_port()
        try:
            return port.read(min(256, port.in_waiting))
        except OSError as exc:
            raise TransportError(f"serial read: {exc}") from exc

    def close(self) -> None:
        port, self._port = self._port, None
        if port is not None:
            try:
                port.close()
            except OSError:
                pass


class LoopbackTransport(Transport):
    def __init__(self, mcu, *, read_chunk: Optional[int] = None) -> None:
        if read_chunk is not None and read_chunk < 1:
            raise ValueError("read_chunk must be >= 1")
        self._mcu = mcu
        self._rx = bytearray()
        self._open = True
        self.read_chunk = read_chunk
        # ---- fault injection (all default to "no fault") ----
        self.connected = True      # False: write()/read() raise TransportError
        self.drop_writes = 0       # next N writes never reach the MCU
        self.drop_replies = 0      # next N MCU replies are lost on the way back
        self.corrupt_replies = 0   # next N MCU replies arrive with a flipped bit
        # ---- observation ----
        self.write_log: List[bytes] = []   # every write the host attempted, in order

    @property
    def is_simulated(self) -> bool:
        return True

    @property
    def is_open(self) -> bool:
        return self._open

    def inject_noise(self, data: bytes) -> None:
        """Make bytes arrive at the host as if the line were noisy."""
        self._rx += data

    def _require_usable(self) -> None:
        if not self._open:
            raise TransportError("transport is closed")
        if not self.connected:
            raise TransportError("transport is disconnected")

    def write(self, data: bytes) -> None:
        self._require_usable()
        data = bytes(data)
        self.write_log.append(data)
        if self.drop_writes > 0:
            self.drop_writes -= 1
            return
        reply = self._mcu.feed(data)
        if not reply:
            return
        if self.drop_replies > 0:
            self.drop_replies -= 1
            return
        if self.corrupt_replies > 0:
            self.corrupt_replies -= 1
            damaged = bytearray(reply)
            damaged[1] ^= 0x01  # inside the checksummed body, so the checksum no longer matches
            reply = bytes(damaged)
        self._rx += reply

    def read(self) -> bytes:
        self._require_usable()
        n = len(self._rx) if self.read_chunk is None else min(self.read_chunk, len(self._rx))
        out = bytes(self._rx[:n])
        del self._rx[:n]
        return out

    def close(self) -> None:
        self._open = False
