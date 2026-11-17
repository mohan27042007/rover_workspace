/*
  esp32_rover_teleop.ino  -  FINAL teleop firmware for the rover
  ---------------------------------------------------------------
  Hardware (this rover, as wired on the bench):
    LEFT  driver (BTS7960/IBT-2): RPWM=GPIO19, LPWM=GPIO18
    RIGHT driver (BTS7960/IBT-2): RPWM=GPIO25, LPWM=GPIO26
    Both drivers' R_EN + L_EN   : GPIO27 (driven HIGH here)
    VCC -> 3V3, GND common with motor-battery minus, B+/B- -> motor battery

  PWM: analogWrite (proven on this hardware - the 20 kHz ledc path did not drive
  these BTS7960 modules reliably).

  USB serial protocol (identical over the Pi's serial or UDP transport), 115200:
    Pi  -> ESP32 : M<left>_<right>   PWM -255..255  (negative = forward, Pi convention)
    ESP32 -> Pi  : E:0:0             encoder placeholder (no encoders wired yet)
                   #...              info lines (ignored by wifi_bridge)

  Safety: no valid M line for 500 ms -> both sides stop.
  No auto-test on boot: motors always start stopped (the Pi resets the ESP32
  when it opens the port, so an auto-test would lurch the rover on every launch).
  WiFi + Bluetooth off.
*/

#include <Arduino.h>
#include <WiFi.h>
#if __has_include("esp_arduino_version.h")
#include "esp_arduino_version.h"
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 1
#endif

// ---------------- pins (this rover, as actually wired) ----------------
// Physical RIGHT driver board is on GPIO25/26, physical LEFT driver on GPIO19/18.
// (Labels swapped vs the original wiring sheet - verified on the bench 2026-11.)
#define L_RPWM_PIN 19
#define L_LPWM_PIN 18
#define R_RPWM_PIN 25
#define R_LPWM_PIN 26
#define EN_PIN     27

// The Pi sends NEGATIVE PWM for forward (legacy convention) -> flip here.
#define INVERT_LEFT_MOTOR   true
#define INVERT_RIGHT_MOTOR  true

// ---------------- timing ----------------
#define SERIAL_BAUD     115200
#define CMD_TIMEOUT_MS  500     // ESP32-side watchdog
#define TELEMETRY_MS    20      // 50 Hz E: lines -> wifi_bridge publishes /odom at 50 Hz
#define DEBUG_ECHO      0       // 1 = echo received lines as "#rx: ..." (bench debugging)

// ---------------- motors ----------------
// signed side command: >0 = forward (RPWM), <0 = reverse (LPWM)
static void setSide(uint8_t rpwmPin, uint8_t lpwmPin, long cmd, bool invert) {
  cmd = constrain(cmd, -255L, 255L);
  if (invert) cmd = -cmd;
  int duty = (int)labs(cmd);
  if (cmd >= 0) { analogWrite(lpwmPin, 0); analogWrite(rpwmPin, duty); }   // never both
  else          { analogWrite(rpwmPin, 0); analogWrite(lpwmPin, duty); }
}

static void driveLR(long l, long r) {
  setSide(L_RPWM_PIN, L_LPWM_PIN, l, INVERT_LEFT_MOTOR);
  setSide(R_RPWM_PIN, R_LPWM_PIN, r, INVERT_RIGHT_MOTOR);
}

static void stopMotors() { driveLR(0, 0); }

// ---------------- serial command parser ----------------
static uint32_t lastCmdMs = 0;
static bool motorsStopped = true;
static char lineBuf[40];
static uint8_t lineLen = 0;

static void handleLine(char *s) {
#if DEBUG_ECHO
  Serial.print("#rx: "); Serial.println(s);
#endif
  if (s[0] != 'M') return;                        // M<left>_<right>
  char *end;
  long l = strtol(s + 1, &end, 10);
  if (end == s + 1 || *end != '_') return;
  char *start = end + 1;
  long r = strtol(start, &end, 10);
  if (end == start || *end != '\0') return;

  driveLR(l, r);
  lastCmdMs = millis();
  motorsStopped = (l == 0 && r == 0);
}

static void readSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;                                // garbage / overflow: drop line
    }
  }
}

// ---------------- setup / loop ----------------
void setup() {
  // Motors stopped as early as possible
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  pinMode(L_RPWM_PIN, OUTPUT);
  pinMode(L_LPWM_PIN, OUTPUT);
  pinMode(R_RPWM_PIN, OUTPUT);
  pinMode(R_LPWM_PIN, OUTPUT);
  stopMotors();

  delay(50);
  digitalWrite(EN_PIN, HIGH);                     // enable both drivers

  WiFi.mode(WIFI_OFF);                            // motor link is USB now
#if ESP_ARDUINO_VERSION_MAJOR < 3
  btStop();
#endif

  Serial.begin(SERIAL_BAUD);
#ifdef ESP_ARDUINO_VERSION_MAJOR
  Serial.printf("#core %d.%d.%d\n", ESP_ARDUINO_VERSION_MAJOR,
                ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH);
#endif
  Serial.println("#esp32_rover_teleop ready (BTS7960, EN=GPIO27, analogWrite)");
  lastCmdMs = millis();
}

void loop() {
  readSerial();

  // Watchdog: Pi silent -> stop
  if (!motorsStopped && millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    stopMotors();
    motorsStopped = true;
    Serial.println("#watchdog stop");
  }

  // 50 Hz encoder placeholder (keeps /odom alive at zero until encoders are wired)
  static uint32_t lastTx = 0;
  if (millis() - lastTx >= TELEMETRY_MS) {
    lastTx = millis();
    Serial.println("E:0:0");
  }
}
