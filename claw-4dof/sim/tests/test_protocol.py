import pytest

from claw.protocol import (
    COMMAND_SIZE,
    TELEMETRY_SIZE,
    Flags,
    MsgType,
    ProtocolError,
    Telemetry,
    pack_command,
    pack_telemetry,
    unpack_command,
    unpack_telemetry,
)


def test_sizes_match_firmware_structs():
    assert COMMAND_SIZE == 16
    assert TELEMETRY_SIZE == 21


def test_command_round_trip():
    data = pack_command(MsgType.CMD, 70000, (1500, 600, 2400, 1234))
    assert unpack_command(data) == (MsgType.CMD, 70000 & 0xFFFF, (1500, 600, 2400, 1234))


def test_command_layout_is_little_endian():
    data = pack_command(MsgType.CMD, 0x0102, (0x0304, 0, 0, 0))
    assert data[:4] == b"UL\x01\x01"
    assert data[4:8] == b"\x02\x01\x04\x03"


def test_telemetry_round_trip():
    t = Telemetry(seq=9, us=(1500, 1400, 1600, 1700), flags=Flags.WATCHDOG | Flags.CLAMPED, rssi=-61, uptime_ms=123456)
    assert unpack_telemetry(pack_telemetry(t)) == t


@pytest.mark.parametrize("corrupt", [lambda d: b"XX" + d[2:], lambda d: d[:2] + b"\x09" + d[3:], lambda d: d[:-1] + bytes([d[-1] ^ 1]), lambda d: d[:-2]])
def test_rejects_bad_packets(corrupt):
    data = pack_command(MsgType.CMD, 1, (1500,) * 4)
    with pytest.raises(ProtocolError):
        unpack_command(corrupt(data))
