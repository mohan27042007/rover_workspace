/*
  esp32_rover_teleop.ino  -  rover motor controller (Pi link + bench commands)
  ---------------------------------------------------------------------------
  Motor behaviour is taken from the sketch that was verified on this rover
  (two BTS7960 / IBT-2 boards, 20 kHz LEDC PWM, soft-start ramp):

    LEFT  driver : RPWM = GPIO25, LPWM = GPIO26
    RIGHT driver : RPWM = GPIO19, LPWM = GPIO18
    Both boards  : R_EN + L_EN = GPIO27 (driven HIGH)
    VCC -> 3V3, GND common with the motor-battery minus, B+/B- -> motor battery

    RPWM = forward, LPWM = reverse, both INVERT flags false, no side swap.

  TWO ways to command it, same sketch:

  1) Pi over USB serial @115200 (this is the teleop path):
       Pi  -> ESP32 : M<left>_<right>   duty -255..255, NEGATIVE = forward
       ESP32 -> Pi  : E:0:0             50 Hz encoder placeholder (no encoders yet)
                      OK/STATUS/...     ignored by wifi_bridge

  2) Arduino Serial Monitor @115200, line ending "Newline" (bench / diagnosis):
       F  B  L  R          forward / backward / turn left / turn right (hold via repeats)
       F2 / B1.5 / L1      same, but run for N seconds then stop (max 30)
       S stop      X kill (driver outputs disabled, motors coast)
       V<0-255> set bench speed      P ping      ? status      H help

  SAFETY: no motion command for CMD_TIMEOUT_MS -> ramped stop. A timed command
  always stops when its time is up. Direction changes always pass through zero,
  so the ramp (not a jerk) handles the reversal.

  No auto-test on boot: the Pi resets the ESP32 when it opens the port, so the
  motors must always start stopped.
*/

#include <Arduino.h>

// =============================== CONFIG ===============================
// 1 = one BTS7960 driving all four motors (forward/back only)
// 2 = two BTS7960s: driver A = LEFT side, driver B = RIGHT side
#define NUM_DRIVERS 2

// Driver A = LEFT side motors
#define A_RPWM 25
#define A_LPWM 26
#define A_EN   27

// Driver B = RIGHT side motors (EN shared with A)
#define B_RPWM 19
#define B_LPWM 18
#define B_EN   27

// Direction trim - verified correct on this rover, leave false.
#define INVERT_A     false
#define INVERT_B     false
#define SWAP_SIDES   false   // true would swap left/right for a/d

const uint32_t SERIAL_BAUD    = 115200;
const uint32_t PWM_FREQ_HZ    = 20000;  // 20 kHz: inaudible, inside BTS7960 limits
const uint8_t  PWM_BITS       = 8;      // duty 0..255
const uint32_t CMD_TIMEOUT_MS = 400;    // link-loss failsafe (Pi sends at 10 Hz)
const uint32_t TELEMETRY_MS   = 20;     // 50 Hz E: lines -> /odom at 50 Hz
const double   MAX_RUN_S      = 30.0;   // longest allowed timed command ("F30")
const uint32_t RAMP_TICK_MS   = 5;
const int      ACCEL_STEP     = 8;      // 0 -> 255 in ~160 ms (soft start, no current spike)
const int      DECEL_STEP     = 32;     // 255 -> 0 in ~40 ms  (fast, controlled stop)
const int      DEFAULT_SPEED  = 180;
const int      TURN_PCT       = 70;     // bench L/R pivot speed as % of drive speed
// ======================================================================

#if NUM_DRIVERS != 1 && NUM_DRIVERS != 2
#error "NUM_DRIVERS must be 1 or 2"
#endif

struct Motor {
  uint8_t rpwm, lpwm, en;
  uint8_t chR, chL;   // LEDC channels (core 2.x only)
  bool    invert;
  int     cur;        // current duty -255..255  (+ = forward)
  int     tgt;        // target duty
};

Motor motors[NUM_DRIVERS] = {
  {A_RPWM, A_LPWM, A_EN, 0, 1, INVERT_A, 0, 0},
#if NUM_DRIVERS == 2
  {B_RPWM, B_LPWM, B_EN, 2, 3, INVERT_B, 0, 0},
#endif
};

char     mode        = 'S';   // 'S' stop, 'F','B','L','R' bench, 'D' direct (Pi)
int      speed       = DEFAULT_SPEED;
bool     enabled     = false;
bool     failsafeHit = false;
uint32_t lastCmdMs   = 0;
uint32_t lastRampMs  = 0;
bool     timedRun    = false;
uint32_t runUntilMs  = 0;

// ---------- PWM layer: hides the core 2.x / 3.x API difference ----------
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmInit(uint8_t pin, uint8_t ch)            { (void)ch; ledcAttach(pin, PWM_FREQ_HZ, PWM_BITS); ledcWrite(pin, 0); }
static void pwmOut (uint8_t pin, uint8_t ch, uint32_t d) { (void)ch; ledcWrite(pin, d); }
#else
static void pwmInit(uint8_t pin, uint8_t ch)            { ledcSetup(ch, PWM_FREQ_HZ, PWM_BITS); ledcAttachPin(pin, ch); ledcWrite(ch, 0); }
static void pwmOut (uint8_t pin, uint8_t ch, uint32_t d) { (void)pin; ledcWrite(ch, d); }
#endif

// Never drive RPWM and LPWM at the same time.
static void writeMotor(const Motor &m) {
  int v = m.invert ? -m.cur : m.cur;
  if (v >= 0) { pwmOut(m.lpwm, m.chL, 0);  pwmOut(m.rpwm, m.chR, (uint32_t)v);  }
  else        { pwmOut(m.rpwm, m.chR, 0);  pwmOut(m.lpwm, m.chL, (uint32_t)-v); }
}

static void setEnable(bool on) {
  enabled = on;
  for (int i = 0; i < NUM_DRIVERS; i++) digitalWrite(motors[i].en, on ? HIGH : LOW);
}

// One ramp step toward the target. Crossing zero is forced to stop at zero for
// one tick, so a direction change never jumps straight from +duty to -duty.
static int stepToward(int cur, int tgt) {
  if (cur == tgt) return cur;
  bool slowingDown = (tgt == 0) || (cur > 0 && tgt < cur) || (cur < 0 && tgt > cur);
  int step = slowingDown ? DECEL_STEP : ACCEL_STEP;
  int next = (cur < tgt) ? min(cur + step, tgt) : max(cur - step, tgt);
  if ((cur > 0 && next < 0) || (cur < 0 && next > 0)) next = 0;
  return next;
}

// Bench modes only ('D' targets are written by the Pi protocol).
static void applyMode() {
  int s = speed;
  int t = speed * TURN_PCT / 100;
  int left = 0, right = 0;
  switch (mode) {
    case 'F': left =  s; right =  s; break;
    case 'B': left = -s; right = -s; break;
    case 'L': left = -t; right =  t; break;   // pivot turn (skid steer)
    case 'R': left =  t; right = -t; break;
    default:  break;                          // 'S' (and 'D': targets already set)
  }
  if (SWAP_SIDES) { int tmp = left; left = right; right = tmp; }
  motors[0].tgt = left;
#if NUM_DRIVERS == 2
  motors[1].tgt = right;
#else
  (void)right;
#endif
}

static void printStatus() {
  Serial.print("STAT mode=");    Serial.print(mode);
  Serial.print(" speed=");       Serial.print(speed);
  Serial.print(" enabled=");     Serial.print(enabled ? 1 : 0);
  Serial.print(" drivers=");     Serial.print(NUM_DRIVERS);
  for (int i = 0; i < NUM_DRIVERS; i++) {
    Serial.print(i == 0 ? " dutyA=" : " dutyB=");
    Serial.print(motors[i].cur);
  }
  Serial.println();
}

// ---------- Pi protocol: M<left>_<right>, negative = forward ----------
// Returns true when the line was a Pi command (even a malformed one), so the
// bench parser never tries to interpret it.
static bool handlePiLine(char *line) {
  if (line[0] != 'M' && line[0] != 'm') return false;

  char *end;
  long l = strtol(line + 1, &end, 10);
  if (end == line + 1 || *end != '_') return true;      // malformed -> ignore
  char *start = end + 1;
  long r = strtol(start, &end, 10);
  if (end == start || *end != '\0') return true;        // malformed -> ignore

  l = constrain(l, -255L, 255L);
  r = constrain(r, -255L, 255L);

  lastCmdMs   = millis();
  failsafeHit = false;
  timedRun    = false;

  if (l == 0 && r == 0) {                               // explicit stop
    if (mode != 'S') { mode = 'S'; applyMode(); }
    return true;
  }

  if (!enabled) setEnable(true);
  mode = 'D';
  // Pi convention: negative = forward. Motor.cur: positive = forward.
  motors[0].tgt = (int)(-l);
#if NUM_DRIVERS == 2
  motors[1].tgt = (int)(-r);
#else
  (void)r;
#endif
  return true;
}

// ---------- bench helpers ----------
static uint32_t parseRunMs(const char *s) {
  char *end;
  double sec = strtod(s, &end);
  if (end == s || sec <= 0) return 0;
  if (sec > MAX_RUN_S) sec = MAX_RUN_S;
  return (uint32_t)(sec * 1000.0);
}

static void startMotion(char c, uint32_t runMs) {
  lastCmdMs = millis(); failsafeHit = false;
  timedRun   = (runMs > 0);
  runUntilMs = lastCmdMs + runMs;
  if (!enabled) setEnable(true);
  bool changed = (mode != c);
  if (changed) { mode = c; applyMode(); }
  if (timedRun) {
    Serial.print("OK "); Serial.print(c); Serial.print(" for ");
    Serial.print((int)runMs); Serial.println(" ms");
  } else if (changed) {
    Serial.print("OK "); Serial.println(c);
  }
}

static void printHelp() {
  Serial.println("Commands (115200, line ending = Newline):");
  Serial.println("  F/B/L/R [sec]  move (hold via repeats, or F2 = 2 s)");
  Serial.println("  S stop   X kill (coast)   V200 speed 0-255   ? status   H help");
  Serial.println("  M<l>_<r>       Pi protocol, negative = forward");
}

static void handleLine(char *line) {
  while (*line == ' ' || *line == '\t') line++;
  if (*line == 0) return;
  if (handlePiLine(line)) return;                 // Pi commands never reach here

  char c = toupper((unsigned char)line[0]);
  switch (c) {
    case 'F': case 'B':
      startMotion(c, parseRunMs(line + 1));
      return;

    case 'L': case 'R':
#if NUM_DRIVERS == 1
      lastCmdMs = millis(); failsafeHit = false; timedRun = false;
      if (mode != 'S') { mode = 'S'; applyMode(); }
      Serial.println("ERR NOSTEER (one BTS7960 cannot turn - needs 2 drivers)");
#else
      startMotion(c, parseRunMs(line + 1));
#endif
      return;

    case 'S':
      lastCmdMs = millis(); failsafeHit = false; timedRun = false;
      if (mode != 'S') { mode = 'S'; applyMode(); Serial.println("OK S"); }
      return;

    case 'X':
      lastCmdMs = millis(); failsafeHit = false; timedRun = false;
      mode = 'S';
      for (int i = 0; i < NUM_DRIVERS; i++) {
        motors[i].cur = motors[i].tgt = 0;
        writeMotor(motors[i]);
      }
      if (enabled) { setEnable(false); Serial.println("OK X"); }
      return;

    case 'V': {
      char *end;
      long v = strtol(line + 1, &end, 10);
      if (end == line + 1) { Serial.println("ERR BADSPEED"); return; }
      lastCmdMs = millis();
      v = constrain(v, 0L, 255L);
      if (v != speed) { speed = (int)v; applyMode(); Serial.print("OK V"); Serial.println(speed); }
      return;
    }

    case 'P': Serial.println("PONG"); return;
    case '?': printStatus();         return;
    case 'H': printHelp();           return;
    default:  Serial.println("ERR UNKNOWN"); return;
  }
}

static void readSerial() {
  static char    buf[40];
  static uint8_t len = 0;
  static bool    overflow = false;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (len > 0 && !overflow) { buf[len] = 0; handleLine(buf); }
      len = 0; overflow = false;
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = c;
    } else {
      overflow = true;   // drop garbage instead of acting on half a command
    }
  }
}

void setup() {
  // Outputs low BEFORE anything else so the motors cannot twitch at boot.
  for (int i = 0; i < NUM_DRIVERS; i++) {   // shared EN pin: set twice, same value
    pinMode(motors[i].en, OUTPUT);   digitalWrite(motors[i].en, LOW);
    pinMode(motors[i].rpwm, OUTPUT); digitalWrite(motors[i].rpwm, LOW);
    pinMode(motors[i].lpwm, OUTPUT); digitalWrite(motors[i].lpwm, LOW);
  }
  for (int i = 0; i < NUM_DRIVERS; i++) {
    pwmInit(motors[i].rpwm, motors[i].chR);
    pwmInit(motors[i].lpwm, motors[i].chL);
  }

  Serial.begin(SERIAL_BAUD);
  setEnable(true);
  lastCmdMs = millis();

  Serial.println();
  Serial.print("READY drivers=");
  Serial.print(NUM_DRIVERS);
  Serial.println(" (LEFT=25/26, RIGHT=19/18, EN=27, 20 kHz)");
  Serial.println("pi protocol: M<left>_<right>  (negative = forward)");
}

void loop() {
  readSerial();
  uint32_t now = millis();

  // ---- failsafe / timed runs (motion modes only) ----
  if (mode != 'S') {
    if (timedRun) {
      if ((int32_t)(now - runUntilMs) >= 0) {
        mode = 'S'; applyMode(); timedRun = false;
        Serial.println("DONE");
      }
    } else if ((now - lastCmdMs) > CMD_TIMEOUT_MS) {
      mode = 'S'; applyMode();
      if (!failsafeHit) { Serial.println("FAILSAFE"); failsafeHit = true; }
    }
  }

  // ---- soft-start / soft-stop ramp ----
  if (now - lastRampMs >= RAMP_TICK_MS) {
    lastRampMs = now;
    for (int i = 0; i < NUM_DRIVERS; i++) {
      int next = stepToward(motors[i].cur, motors[i].tgt);
      if (next != motors[i].cur) { motors[i].cur = next; writeMotor(motors[i]); }
    }
  }

  // ---- 50 Hz encoder placeholder so /odom stays alive ----
  static uint32_t lastTx = 0;
  if (now - lastTx >= TELEMETRY_MS) {
    lastTx = now;
    Serial.println("E:0:0");
  }
}
