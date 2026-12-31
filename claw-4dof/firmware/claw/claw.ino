// DeskArm claw firmware: Wi-Fi UDP servo control with clamping, slew limiting,
// watchdog and e-stop, plus a serial CLI for bench testing.
#include <Arduino.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "config.h"
#include "protocol.h"

static float current_us[NUM_JOINTS];
static uint16_t target_us[NUM_JOINTS];

static bool attached = false;
static bool estop = false;
static bool watchdog = false;
static bool clamped = false;
static bool net_control = false;  // watchdog only applies to network control

static uint32_t last_cmd_ms = 0;
static uint16_t last_seq = 0;

static WiFiUDP udp;
static IPAddress peer_ip;
static uint16_t peer_port = 0;

// ---------------------------------------------------------------- servos

// Servo PWM on the LEDC peripheral: 50 Hz, 14-bit duty (20000 us period).
constexpr uint32_t PWM_HZ = 50;
constexpr uint8_t PWM_BITS = 14;

static void pwm_write_us(int ch, float us) {
  uint32_t duty = (uint32_t)lroundf(us * ((1 << PWM_BITS) - 1) / (1000000.0f / PWM_HZ));
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(SERVO_PINS[ch], duty);
#else
  ledcWrite(ch, duty);
#endif
}

static void pwm_attach(int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(SERVO_PINS[ch], PWM_HZ, PWM_BITS);
#else
  ledcSetup(ch, PWM_HZ, PWM_BITS);
  ledcAttachPin(SERVO_PINS[ch], ch);
#endif
}

static void pwm_detach(int ch) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(SERVO_PINS[ch]);
#else
  ledcDetachPin(SERVO_PINS[ch]);
#endif
  digitalWrite(SERVO_PINS[ch], LOW);
}

static uint16_t clamp_us(int ch, int us) {
  if (us < US_MIN[ch]) { clamped = true; return US_MIN[ch]; }
  if (us > US_MAX[ch]) { clamped = true; return US_MAX[ch]; }
  return us;
}

static void attach_all() {
  if (attached) return;
  for (int i = 0; i < NUM_JOINTS; i++) {
    pwm_attach(i);
    pwm_write_us(i, current_us[i]);
  }
  attached = true;
}

static void detach_all() {
  if (!attached) return;
  for (int i = 0; i < NUM_JOINTS; i++) pwm_detach(i);
  attached = false;
}

static void set_targets(const uint16_t* us) {
  clamped = false;
  for (int i = 0; i < NUM_JOINTS; i++) target_us[i] = clamp_us(i, us[i]);
}

static void hold_current_pose() {
  for (int i = 0; i < NUM_JOINTS; i++) target_us[i] = (uint16_t)lroundf(current_us[i]);
}

static void update_servos(float dt) {
  const float max_step = SLEW_US_PER_S * dt;
  for (int i = 0; i < NUM_JOINTS; i++) {
    float err = (float)target_us[i] - current_us[i];
    if (err > max_step) err = max_step;
    if (err < -max_step) err = -max_step;
    current_us[i] += err;
    if (attached) pwm_write_us(i, current_us[i]);
  }
}

static uint8_t status_flags() {
  uint8_t f = 0;
  if (estop) f |= proto::F_ESTOP;
  if (watchdog) f |= proto::F_WATCHDOG;
  if (clamped) f |= proto::F_CLAMPED;
  if (!attached) f |= proto::F_DETACHED;
  return f;
}

// ---------------------------------------------------------------- network

static void send_telemetry() {
  if (peer_port == 0) return;
  proto::Telemetry t;
  t.magic[0] = proto::MAGIC0;
  t.magic[1] = proto::MAGIC1;
  t.version = proto::VERSION;
  t.type = proto::TELEMETRY;
  t.seq = last_seq;
  for (int i = 0; i < NUM_JOINTS; i++) t.us[i] = (uint16_t)lroundf(current_us[i]);
  t.flags = status_flags();
  t.rssi = (WiFi.getMode() == WIFI_STA) ? (int8_t)WiFi.RSSI() : 0;
  t.uptime_ms = millis();
  t.checksum = proto::xor_checksum((const uint8_t*)&t, sizeof(t) - 1);
  udp.beginPacket(peer_ip, peer_port);
  udp.write((const uint8_t*)&t, sizeof(t));
  udp.endPacket();
}

static void handle_packet(const proto::Command& c) {
  switch (c.type) {
    case proto::CMD:
      last_seq = c.seq;
      if (estop) return;  // latched until RESUME
      {
        uint16_t us[NUM_JOINTS];  // copy out: c.us may be unaligned (packed struct)
        memcpy(us, c.us, sizeof(us));
        set_targets(us);
      }
      last_cmd_ms = millis();
      net_control = true;
      watchdog = false;
      attach_all();
      break;
    case proto::PING:
      send_telemetry();
      break;
    case proto::ESTOP:
      estop = true;
      hold_current_pose();
      detach_all();
      Serial.println("ESTOP: servos released");
      break;
    case proto::RESUME:
      estop = false;
      Serial.println("RESUME: next CMD re-enables servos");
      break;
  }
}

static void poll_udp() {
  int size = udp.parsePacket();
  while (size > 0) {
    proto::Command c;
    if (size == (int)sizeof(c) && udp.read((uint8_t*)&c, sizeof(c)) == (int)sizeof(c) &&
        c.magic[0] == proto::MAGIC0 && c.magic[1] == proto::MAGIC1 &&
        c.version == proto::VERSION &&
        c.checksum == proto::xor_checksum((const uint8_t*)&c, sizeof(c) - 1)) {
      peer_ip = udp.remoteIP();
      peer_port = udp.remotePort();
      handle_packet(c);
    } else {
      while (udp.available()) udp.read();  // drop malformed packet
    }
    size = udp.parsePacket();
  }
}

static void wifi_begin() {
  if (strlen(WIFI_SSID) > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);  // power save adds 100+ ms of latency
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.printf("Connecting to %s", WIFI_SSID);
    uint32_t start = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_CONNECT_TIMEOUT_MS) {
      delay(250);
      Serial.print('.');
    }
    Serial.println();
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("Wi-Fi connected, IP %s, RSSI %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.RSSI());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    Serial.printf("Access point '%s' started, IP %s\n", AP_SSID,
                  WiFi.softAPIP().toString().c_str());
  }
  if (MDNS.begin(MDNS_NAME)) {
    MDNS.addService("claw", "udp", UDP_PORT);
    Serial.printf("mDNS: %s.local\n", MDNS_NAME);
  }
  udp.begin(UDP_PORT);
  Serial.printf("UDP listening on %u\n", UDP_PORT);
}

// ---------------------------------------------------------------- serial CLI

static void print_info() {
  Serial.printf("attached=%d estop=%d watchdog=%d clamped=%d net=%d seq=%u\n", attached, estop,
                watchdog, clamped, net_control, last_seq);
  for (int i = 0; i < NUM_JOINTS; i++) {
    Serial.printf("  ch%d %-8s pin %2u  now %4d  target %4u  [%u..%u]\n", i, JOINT_NAMES[i],
                  SERVO_PINS[i], (int)lroundf(current_us[i]), target_us[i], US_MIN[i], US_MAX[i]);
  }
}

static void print_help() {
  Serial.println("Commands:");
  Serial.println("  s <ch> <us>            set one channel (e.g. s 0 1500)");
  Serial.println("  a <us0> <us1> <us2> <us3>  set all channels");
  Serial.println("  h                      go to home pose");
  Serial.println("  d                      release servos (limp)");
  Serial.println("  e                      enable servos");
  Serial.println("  i                      info");
}

static void poll_serial() {
  if (!Serial.available()) return;
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line.isEmpty()) return;

  net_control = false;  // bench mode: no watchdog
  watchdog = false;
  char cmd = line.charAt(0);
  int ch, v[NUM_JOINTS];
  if (cmd == 's' && sscanf(line.c_str(), "s %d %d", &ch, &v[0]) == 2 && ch >= 0 && ch < NUM_JOINTS) {
    clamped = false;
    target_us[ch] = clamp_us(ch, v[0]);
    attach_all();
    Serial.printf("ch%d -> %u%s\n", ch, target_us[ch], clamped ? " (clamped)" : "");
  } else if (cmd == 'a' && sscanf(line.c_str(), "a %d %d %d %d", &v[0], &v[1], &v[2], &v[3]) == 4) {
    uint16_t us[NUM_JOINTS];
    for (int i = 0; i < NUM_JOINTS; i++) us[i] = (uint16_t)constrain(v[i], 0, 65535);
    set_targets(us);
    attach_all();
    print_info();
  } else if (cmd == 'h') {
    set_targets(HOME_US);
    attach_all();
  } else if (cmd == 'd') {
    detach_all();
  } else if (cmd == 'e') {
    estop = false;
    attach_all();
  } else if (cmd == 'i') {
    print_info();
  } else {
    print_help();
  }
}

// ---------------------------------------------------------------- main

void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\nUpper Limit Labs - DeskArm claw firmware");

  for (int i = 0; i < NUM_JOINTS; i++) {
    pinMode(SERVO_PINS[i], OUTPUT);
    current_us[i] = HOME_US[i];
    target_us[i] = HOME_US[i];
  }
  attach_all();  // arm moves to home pose on power-up

  wifi_begin();
  print_help();
}

void loop() {
  static uint32_t last_tick = millis();
  static uint32_t last_tel = 0;

  poll_udp();
  poll_serial();

  uint32_t now = millis();
  if (net_control && !watchdog && !estop && now - last_cmd_ms > WATCHDOG_MS) {
    watchdog = true;
    hold_current_pose();
    Serial.println("WATCHDOG: no commands, holding pose");
  }

  if (now - last_tick >= CONTROL_PERIOD_MS) {
    update_servos((now - last_tick) / 1000.0f);
    last_tick = now;
  }

  if (now - last_tel >= TELEMETRY_PERIOD_MS) {
    send_telemetry();
    last_tel = now;
  }
}
