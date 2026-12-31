// Wire protocol shared with sim/claw/protocol.py. See docs/protocol.md.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace proto {

constexpr uint8_t MAGIC0 = 'U';
constexpr uint8_t MAGIC1 = 'L';
constexpr uint8_t VERSION = 1;
constexpr int NUM_CH = 4;

enum MsgType : uint8_t {
  CMD = 0x01,
  PING = 0x02,
  ESTOP = 0x03,
  RESUME = 0x04,
  TELEMETRY = 0x81,
};

enum Flags : uint8_t {
  F_ESTOP = 1 << 0,
  F_WATCHDOG = 1 << 1,
  F_CLAMPED = 1 << 2,
  F_DETACHED = 1 << 3,
};

struct __attribute__((packed)) Command {
  uint8_t magic[2];
  uint8_t version;
  uint8_t type;
  uint16_t seq;
  uint16_t us[NUM_CH];
  uint8_t flags;
  uint8_t checksum;
};
static_assert(sizeof(Command) == 16, "Command must be 16 bytes");

struct __attribute__((packed)) Telemetry {
  uint8_t magic[2];
  uint8_t version;
  uint8_t type;
  uint16_t seq;
  uint16_t us[NUM_CH];
  uint8_t flags;
  int8_t rssi;
  uint32_t uptime_ms;
  uint8_t checksum;
};
static_assert(sizeof(Telemetry) == 21, "Telemetry must be 21 bytes");

inline uint8_t xor_checksum(const uint8_t* bytes, size_t n) {
  uint8_t c = 0;
  for (size_t i = 0; i < n; i++) c ^= bytes[i];
  return c;
}

}  // namespace proto
