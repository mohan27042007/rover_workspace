/*
  esp32_rover_diag.ino  -  BENCH DIAGNOSTIC ONLY  (wheels OFF the ground!)
  -----------------------------------------------------------------------
  Why this exists: the "which key does what" symptoms stopped being consistent
  with the code, so this sketch removes ALL logic (no PWM, no invert flags,
  no left/right labels). It drives ONE DRIVER INPUT PIN at 100% duty
  (digitalWrite HIGH) for a few seconds and tells you which one it is.

  Once we know, for each of the 4 pins, which physical wheels move and in
  which direction, the real firmware is derived by measurement - not guessing.

  Serial Monitor: 115200, line ending Both NL & CR.

  MENU
    1  GPIO25 HIGH, 3 s     (left driver  RPWM)
    2  GPIO26 HIGH, 3 s     (left driver  LPWM)
    3  GPIO19 HIGH, 3 s     (right driver RPWM)
    4  GPIO18 HIGH, 3 s     (right driver LPWM)
    5  GPIO25+GPIO19 HIGH, 6 s   (both "RPWM" pins together)
    6  GPIO26+GPIO18 HIGH, 6 s   (both "LPWM" pins together)
    0  stop now
    M<l>_<r>  passthrough (same as the real firmware) - only used to watch the
              "#rx:" echo and confirm what the Pi is actually sending.

  All four pins + EN (GPIO27) are held LOW / disabled between tests.
*/

#include <Arduino.h>
#include <WiFi.h>
#if __has_include("esp_arduino_version.h")
#include "esp_arduino_version.h"
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 1
#endif

#define PIN_L_RPWM 25
#define PIN_L_LPWM 26
#define PIN_R_RPWM 19
#define PIN_R_LPWM 18
#define EN_PIN     27

#define SERIAL_BAUD 115200

static const uint8_t ALL_PINS[4] = { PIN_L_RPWM, PIN_L_LPWM, PIN_R_RPWM, PIN_R_LPWM };

static void allLow() {
  for (uint8_t i = 0; i < 4; i++) digitalWrite(ALL_PINS[i], LOW);
}

static void pulse(const uint8_t *pins, uint8_t n, const char *label, uint32_t ms) {
  allLow();
  Serial.printf("#TEST %s ->", label);
  for (uint8_t i = 0; i < n; i++) {
    digitalWrite(pins[i], HIGH);
    Serial.printf(" GPIO%d=HIGH", pins[i]);
  }
  Serial.printf("  (%lu ms)\n", (unsigned long)ms);

  uint32_t t0 = millis();
  while (millis() - t0 < ms) delay(10);

  allLow();
  Serial.println("#TEST done -> all pins LOW");
}

static void menu() {
  Serial.println();
  Serial.println("# ---- MENU (wheels OFF the ground) ----");
  Serial.println("# 1 = GPIO25 HIGH 3s   (left  RPWM)");
  Serial.println("# 2 = GPIO26 HIGH 3s   (left  LPWM)");
  Serial.println("# 3 = GPIO19 HIGH 3s   (right RPWM)");
  Serial.println("# 4 = GPIO18 HIGH 3s   (right LPWM)");
  Serial.println("# 5 = GPIO25+19 HIGH 6s");
  Serial.println("# 6 = GPIO26+18 HIGH 6s");
  Serial.println("# 0 = stop");
  Serial.println("# M<l>_<r> = passthrough (echo only, see #rx:)");
  Serial.println("# -------------------------------------");
}

// ---- minimal M passthrough, only to see what the Pi sends ----
static void setSide(uint8_t rpwmPin, uint8_t lpwmPin, long cmd) {
  cmd = constrain(cmd, -255L, 255L);
  cmd = -cmd;                              // same invert as the real firmware
  int duty = (int)labs(cmd);
  if (cmd >= 0) { analogWrite(lpwmPin, 0); analogWrite(rpwmPin, duty); }
  else          { analogWrite(rpwmPin, 0); analogWrite(lpwmPin, duty); }
}

static char lineBuf[40];
static uint8_t lineLen = 0;
static uint32_t lastCmdMs = 0;
static bool motorsStopped = true;

static void handleLine(char *s) {
  Serial.print("#rx: ");
  Serial.println(s);

  if (s[0] != 'M') return;
  char *end;
  long l = strtol(s + 1, &end, 10);
  if (end == s + 1 || *end != '_') return;
  char *start = end + 1;
  long r = strtol(start, &end, 10);
  if (end == start || *end != '\0') return;

  setSide(PIN_L_RPWM, PIN_L_LPWM, l);
  setSide(PIN_R_RPWM, PIN_R_LPWM, r);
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
      continue;
    }

    // single-key menu commands
    if (lineLen == 0) {
      if (c >= '0' && c <= '6') {
        static const uint8_t p1[] = { PIN_L_RPWM };
        static const uint8_t p2[] = { PIN_L_LPWM };
        static const uint8_t p3[] = { PIN_R_RPWM };
        static const uint8_t p4[] = { PIN_R_LPWM };
        static const uint8_t p5[] = { PIN_L_RPWM, PIN_R_RPWM };
        static const uint8_t p6[] = { PIN_L_LPWM, PIN_R_LPWM };

        switch (c) {
          case '1': pulse(p1, 1, "GPIO25 (left RPWM)", 3000);  break;
          case '2': pulse(p2, 1, "GPIO26 (left LPWM)", 3000);  break;
          case '3': pulse(p3, 1, "GPIO19 (right RPWM)", 3000); break;
          case '4': pulse(p4, 1, "GPIO18 (right LPWM)", 3000); break;
          case '5': pulse(p5, 2, "GPIO25+19", 6000);           break;
          case '6': pulse(p6, 2, "GPIO26+18", 6000);           break;
          case '0':
            allLow();
            motorsStopped = true;
            Serial.println("#STOP all pins LOW");
            break;
        }
        menu();
        continue;
      }
    }

    if (lineLen < sizeof(lineBuf) - 1) lineBuf[lineLen++] = c;
    else lineLen = 0;
  }
}

void setup() {
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);

  for (uint8_t i = 0; i < 4; i++) pinMode(ALL_PINS[i], OUTPUT);
  allLow();
  delay(50);

  digitalWrite(EN_PIN, HIGH);          // both drivers enabled

  WiFi.mode(WIFI_OFF);
#if ESP_ARDUINO_VERSION_MAJOR < 3
  btStop();
#endif

  Serial.begin(SERIAL_BAUD);
  delay(200);
#ifdef ESP_ARDUINO_VERSION_MAJOR
  Serial.printf("#core %d.%d.%d\n", ESP_ARDUINO_VERSION_MAJOR,
                ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH);
#endif
  Serial.println("#esp32_rover_diag ready - wheels OFF the ground!");
  Serial.printf("#EN GPIO%d = %d (must be 1)\n", EN_PIN, digitalRead(EN_PIN));
  menu();
}

void loop() {
  readSerial();

  if (!motorsStopped && millis() - lastCmdMs > 500) {
    allLow();
    motorsStopped = true;
    Serial.println("#watchdog stop");
  }
}
