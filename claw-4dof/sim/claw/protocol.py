"""Wire protocol shared with firmware/claw/protocol.h. See docs/protocol.md."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from enum import IntEnum, IntFlag

MAGIC = b"UL"
VERSION = 1
NUM_CH = 4
PORT = 9870


class MsgType(IntEnum):
    CMD = 0x01
    PING = 0x02
    ESTOP = 0x03
    RESUME = 0x04
    TELEMETRY = 0x81


class Flags(IntFlag):
    ESTOP = 1 << 0
    WATCHDOG = 1 << 1
    CLAMPED = 1 << 2
    DETACHED = 1 << 3


# Layouts without the trailing checksum byte.
_COMMAND = struct.Struct("<2sBBH4HB")  # 15 bytes + checksum = 16
_TELEMETRY = struct.Struct("<2sBBH4HBbI")  # 20 bytes + checksum = 21
COMMAND_SIZE = _COMMAND.size + 1
TELEMETRY_SIZE = _TELEMETRY.size + 1


class ProtocolError(ValueError):
    pass


def xor_checksum(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
    return c


def pack_command(msg_type: MsgType, seq: int, us: tuple[int, ...] | list[int] = (0,) * NUM_CH) -> bytes:
    if len(us) != NUM_CH:
        raise ValueError(f"expected {NUM_CH} channels, got {len(us)}")
    body = _COMMAND.pack(MAGIC, VERSION, msg_type, seq & 0xFFFF, *(int(u) for u in us), 0)
    return body + bytes([xor_checksum(body)])


@dataclass(frozen=True)
class Telemetry:
    seq: int
    us: tuple[int, ...]
    flags: Flags
    rssi: int
    uptime_ms: int


def _check(data: bytes, size: int) -> None:
    if len(data) != size:
        raise ProtocolError(f"expected {size} bytes, got {len(data)}")
    if data[:2] != MAGIC:
        raise ProtocolError("bad magic")
    if data[2] != VERSION:
        raise ProtocolError(f"unsupported version {data[2]}")
    if xor_checksum(data[:-1]) != data[-1]:
        raise ProtocolError("bad checksum")


def unpack_command(data: bytes) -> tuple[MsgType, int, tuple[int, ...]]:
    _check(data, COMMAND_SIZE)
    _, _, msg_type, seq, *us, _flags = _COMMAND.unpack(data[:-1])
    return MsgType(msg_type), seq, tuple(us)


def pack_telemetry(t: Telemetry) -> bytes:
    """Used by tests and the fake device. The ESP32 builds this in C++."""
    body = _TELEMETRY.pack(MAGIC, VERSION, MsgType.TELEMETRY, t.seq, *t.us, int(t.flags), t.rssi, t.uptime_ms)
    return body + bytes([xor_checksum(body)])


def unpack_telemetry(data: bytes) -> Telemetry:
    _check(data, TELEMETRY_SIZE)
    _, _, msg_type, seq, *rest = _TELEMETRY.unpack(data[:-1])
    if msg_type != MsgType.TELEMETRY:
        raise ProtocolError(f"not telemetry: {msg_type:#x}")
    us, (flags, rssi, uptime) = tuple(rest[:NUM_CH]), rest[NUM_CH:]
    return Telemetry(seq=seq, us=us, flags=Flags(flags), rssi=rssi, uptime_ms=uptime)
