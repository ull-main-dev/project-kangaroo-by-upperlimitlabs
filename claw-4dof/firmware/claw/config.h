// Hardware and network configuration for the DeskArm claw.
// Put Wi-Fi credentials in secrets.h in this folder (gitignored), see secrets.example.h.
#pragma once
#include <stdint.h>

#if __has_include("secrets.h")
#include "secrets.h"
#endif

#ifndef WIFI_SSID
#define WIFI_SSID ""
#define WIFI_PASS ""
#endif

// Fallback access point when the configured Wi-Fi is missing or unreachable.
constexpr const char* AP_SSID = "ULL-Claw";
constexpr const char* AP_PASS = "upperlimit";  // min 8 chars
constexpr const char* MDNS_NAME = "claw";      // -> claw.local
constexpr uint16_t UDP_PORT = 9870;
constexpr uint32_t WIFI_CONNECT_TIMEOUT_MS = 15000;

// Joint order everywhere: base, shoulder, elbow, gripper.
constexpr int NUM_JOINTS = 4;
constexpr const char* JOINT_NAMES[NUM_JOINTS] = {"base", "shoulder", "elbow", "gripper"};

// PWM pins on the LEFT header of the ESP32-S3-DevKitC-1 (N16R8), next to 5V/GND.
// Avoid on this board: 0, 3, 45, 46 (strapping), 19/20 (USB), 26-32 (flash),
// 33-37 (octal PSRAM on R8), 43/44 (UART0), 38/48 (RGB LED, board-dependent).
constexpr uint8_t SERVO_PINS[NUM_JOINTS] = {11, 12, 13, 14};

// Hard safety limits in microseconds. Start conservative, widen after calibration.
constexpr uint16_t US_MIN[NUM_JOINTS] = {700, 700, 700, 1000};
constexpr uint16_t US_MAX[NUM_JOINTS] = {2300, 2300, 2300, 2000};
constexpr uint16_t HOME_US[NUM_JOINTS] = {1500, 1500, 1500, 1500};

// Max output change speed. ~11 us per degree on a 180 deg servo, so 1500 us/s ~ 135 deg/s.
constexpr float SLEW_US_PER_S = 1500.0f;

constexpr uint32_t WATCHDOG_MS = 500;
constexpr uint32_t CONTROL_PERIOD_MS = 10;    // servo update rate: 100 Hz
constexpr uint32_t TELEMETRY_PERIOD_MS = 100; // 10 Hz
