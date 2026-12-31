# Claw Wi‑Fi Protocol (v1)

The contract between the laptop (`sim/claw/protocol.py`) and the ESP32 (`firmware/claw/protocol.h`).
Change both files together and bump `VERSION` if the layout changes.

## Transport

- **UDP**, ESP32 listens on port **9870**.
- The laptop sends `CMD` at **50 Hz**, and keeps sending even when the pose does not change (this keeps the watchdog fed).
- The ESP32 replies with `TELEMETRY` to the **source IP:port of the last valid packet** at 10 Hz, and right away after `PING`.
- Host name: `claw.local` (mDNS). If mDNS is not available on your OS, use the IP printed on the serial monitor at boot.
- If the ESP32 cannot join the configured Wi‑Fi, it starts its own access point `ULL-Claw` (IP `192.168.4.1`).

All integers are **little‑endian**. `checksum` = XOR of every byte before it.

## Command packet (laptop → ESP32), 16 bytes

| Offset | Size | Field | Notes |
|---|---|---|---|
| 0 | 2 | magic | ASCII `"UL"` |
| 2 | 1 | version | `1` |
| 3 | 1 | type | `0x01` CMD, `0x02` PING, `0x03` ESTOP, `0x04` RESUME |
| 4 | 2 | seq | u16, increments per packet, wraps |
| 6 | 8 | us[4] | u16 pulse width in µs per channel: base, shoulder, elbow, gripper |
| 14 | 1 | flags | reserved, send `0` |
| 15 | 1 | checksum | XOR of bytes 0..14 |

`us` is only used by `CMD`. For other types, send zeros.

## Telemetry packet (ESP32 → laptop), 21 bytes

| Offset | Size | Field | Notes |
|---|---|---|---|
| 0 | 2 | magic | `"UL"` |
| 2 | 1 | version | `1` |
| 3 | 1 | type | `0x81` |
| 4 | 2 | seq | last received command `seq` |
| 6 | 8 | us[4] | pulse width currently output (after clamp and slew) |
| 14 | 1 | flags | bit0 ESTOP, bit1 WATCHDOG, bit2 CLAMPED, bit3 DETACHED |
| 15 | 1 | rssi | i8, dBm |
| 16 | 4 | uptime_ms | u32 |
| 20 | 1 | checksum | XOR of bytes 0..19 |

Hobby servos have no position sensor, so `us` is the **commanded** output, not the measured position.

## Safety behaviour (firmware)

- **Clamp**: every channel is clamped to `US_MIN..US_MAX` from `config.h`. `CLAMPED` is set if a command was out of range.
- **Slew limit**: outputs move toward the target at most `SLEW_US_PER_S`.
- **Watchdog**: if no `CMD` arrives for 500 ms while under network control, the arm **holds its current pose** and sets `WATCHDOG`. The next `CMD` clears it.
- **ESTOP**: stops PWM on all servos (they go limp) and latches. `RESUME` clears the latch. The next `CMD` turns the servos back on.
