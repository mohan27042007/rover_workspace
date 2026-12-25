/*
 * rover_esp32.ino  -  Low-level motor controller for a 4-wheel skid-steer rover
 *
 *  ESP32  <--USB serial 115200-->  Raspberry Pi 4 (ROS 2 node: esp32_bridge)
 *  2x BTS7960 (IBT-2): one driver per side, the two motors of a side wired in parallel.
 *
 *  Serial protocol (ASCII, one command per line, '\n' terminated)
 *    Pi  -> ESP32:
 *      V <left_mps> <right_mps>          target wheel speeds in m/s
 *      C <ticks_per_m> <max_mps> <pwm_min> <kp> <ki> <closed_loop>   config (sent by Pi at startup)
 *      P <left_pwm> <right_pwm>          raw PWM -255..255 (for testing only, still watchdog-protected)
 *      S                                 stop
 *    ESP32 -> Pi:
 *      READY                             after boot
 *      E <left_ticks> <right_ticks> <millis>   at 50 Hz (ticks stay 0 if no encoders)
 *
 *  Safety: if no V/P command for CMD_TIMEOUT_MS, motors stop.
 *
 *  Works with ESP32 Arduino core 2.x and 3.x.
 */

#include <Arduino.h>

// ======================= EDIT THIS SECTION =======================
#define HAS_ENCODERS 1          // 1 = you have quadrature wheel encoders wired below

// BTS7960 #1  (LEFT side: FL + RL motors)
const int L_RPWM = 25;
const int L_LPWM = 26;
// BTS7960 #2  (RIGHT side: FR + RR motors)
const int R_RPWM = 19;
const int R_LPWM = 18;
// All four enable pins (L R_EN, L L_EN, R R_EN, R L_EN) are tied to this one pin
const int EN_PIN = 27;

// Flip these if a side spins the wrong way when commanded forward
const bool L_MOTOR_INVERT = false;
const bool R_MOTOR_INVERT = true;    // right side is usually mirrored

// Encoders: one per side, taken from the REAR motors (RL, RR).
// Motor connector: C1 = channel A, C2 = channel B, VCC/3V3 = ESP32 3V3, GND = ESP32 GND.
// These pins have internal pull-ups (enabled below). Encoder VCC must be 3.3V, NOT 5V.
const int L_ENC_A = 32;   // RL motor C1
const int L_ENC_B = 33;   // RL motor C2
const int R_ENC_A = 13;   // RR motor C1
const int R_ENC_B = 14;   // RR motor C2
const bool L_ENC_INVERT = false;     // flip so forward motion gives increasing ticks
const bool R_ENC_INVERT = true;

// Defaults (overwritten by the C command from the Pi)
float TICKS_PER_M  = 4900.0;   // encoder ticks per metre of wheel travel
float MAX_MPS      = 0.60;     // wheel speed at PWM 255 (measure it!)
int   PWM_MIN      = 60;       // smallest PWM that actually moves the rover
float KP           = 150.0;    // PI gains (PWM per m/s error), closed loop only
float KI           = 300.0;
bool  CLOSED_LOOP  = false;

const uint32_t CMD_TIMEOUT_MS = 500;   // stop if Pi goes silent
const uint32_t LOOP_MS        = 20;    // 50 Hz control loop
const int      PWM_SLEW       = 12;    // max PWM change per loop (soft start, protects drivers/battery)
const int      PWM_FREQ       = 20000; // 20 kHz: silent and within BTS7960 limits
const int      PWM_RES        = 8;     // 0..255
// ================================================================

volatile long encL = 0, encR = 0;

#if HAS_ENCODERS
void IRAM_ATTR isrL() {
  bool a = digitalRead(L_ENC_A), b = digitalRead(L_ENC_B);
  encL += ((a == b) ^ L_ENC_INVERT) ? 1 : -1;
}
void IRAM_ATTR isrR() {
  bool a = digitalRead(R_ENC_A), b = digitalRead(R_ENC_B);
  encR += ((a == b) ^ R_ENC_INVERT) ? 1 : -1;
}
#endif

// ---------- PWM helpers (core 2.x / 3.x compatible) ----------
const int pwmPins[4] = {L_RPWM, L_LPWM, R_RPWM, R_LPWM};

void pwmSetup() {
  for (int i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(pwmPins[i], PWM_FREQ, PWM_RES);
#else
    ledcSetup(i, PWM_FREQ, PWM_RES);
    ledcAttachPin(pwmPins[i], i);
#endif
  }
}

void pwmWrite(int idx, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pwmPins[idx], duty);
#else
  ledcWrite(idx, duty);
#endif
}

// side: 0 = left, 1 = right. pwm: -255..255
void setMotor(int side, int pwm, bool invert) {
  if (invert) pwm = -pwm;
  pwm = constrain(pwm, -255, 255);
  int fwdIdx = side * 2, revIdx = side * 2 + 1;
  if (pwm >= 0) { pwmWrite(revIdx, 0); pwmWrite(fwdIdx, pwm); }
  else          { pwmWrite(fwdIdx, 0); pwmWrite(revIdx, -pwm); }
}

// ---------- control state ----------
float targetL = 0, targetR = 0;      // m/s
int   rawL = 0, rawR = 0;            // raw PWM mode
bool  rawMode = false;
int   outL = 0, outR = 0;            // PWM currently applied (after slew)
float integL = 0, integR = 0;
long  prevEncL = 0, prevEncR = 0;
uint32_t lastCmdMs = 0, lastLoopMs = 0;

char lineBuf[96];
int  lineLen = 0;

// Open-loop feed-forward: m/s -> PWM, with dead-band compensation
int feedForward(float v) {
  if (fabs(v) < 0.005f) return 0;
  float frac = fabs(v) / MAX_MPS;
  int pwm = PWM_MIN + (int)(frac * (255 - PWM_MIN));
  pwm = constrain(pwm, 0, 255);
  return v > 0 ? pwm : -pwm;
}

int slew(int current, int target) {
  if (target > current + PWM_SLEW) return current + PWM_SLEW;
  if (target < current - PWM_SLEW) return current - PWM_SLEW;
  return target;
}

void handleLine(char *line) {
  char *p = line;
  char cmd = *p++;
  switch (cmd) {
    case 'V': {
      targetL = strtof(p, &p);
      targetR = strtof(p, &p);
      rawMode = false;
      lastCmdMs = millis();
      break;
    }
    case 'P': {
      rawL = (int)strtol(p, &p, 10);
      rawR = (int)strtol(p, &p, 10);
      rawMode = true;
      lastCmdMs = millis();
      break;
    }
    case 'C': {
      float tpm = strtof(p, &p);
      float mx  = strtof(p, &p);
      int   pmn = (int)strtol(p, &p, 10);
      float kp  = strtof(p, &p);
      float ki  = strtof(p, &p);
      int   cl  = (int)strtol(p, &p, 10);
      if (tpm > 0) TICKS_PER_M = tpm;
      if (mx > 0)  MAX_MPS = mx;
      PWM_MIN = constrain(pmn, 0, 200);
      KP = kp; KI = ki;
      CLOSED_LOOP = (cl == 1) && HAS_ENCODERS;
      integL = integR = 0;
      Serial.printf("CFG tpm=%.1f max=%.2f pwm_min=%d kp=%.1f ki=%.1f closed=%d\n",
                    TICKS_PER_M, MAX_MPS, PWM_MIN, KP, KI, CLOSED_LOOP);
      break;
    }
    case 'S': {
      targetL = targetR = 0; rawL = rawR = 0; rawMode = false;
      break;
    }
    default: break;
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) { lineBuf[lineLen] = 0; handleLine(lineBuf); lineLen = 0; }
    } else if (lineLen < (int)sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;  // overflow -> drop line
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);           // drivers off while PWM is being set up
  pwmSetup();
  setMotor(0, 0, false); setMotor(1, 0, false);
  digitalWrite(EN_PIN, HIGH);          // both drivers on

#if HAS_ENCODERS
  pinMode(L_ENC_A, INPUT_PULLUP); pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrR, CHANGE);
#endif

  lastLoopMs = millis();
  Serial.println("READY");
}

void loop() {
  readSerial();

  uint32_t now = millis();
  if (now - lastLoopMs < LOOP_MS) return;
  float dt = (now - lastLoopMs) / 1000.0f;
  lastLoopMs = now;

  // snapshot encoders
  noInterrupts();
  long eL = encL, eR = encR;
  interrupts();

  bool timedOut = (now - lastCmdMs) > CMD_TIMEOUT_MS;
  int wantL = 0, wantR = 0;

  if (timedOut) {
    wantL = wantR = 0;
    integL = integR = 0;
  } else if (rawMode) {
    wantL = rawL; wantR = rawR;
  } else if (CLOSED_LOOP) {
    float measL = (eL - prevEncL) / TICKS_PER_M / dt;
    float measR = (eR - prevEncR) / TICKS_PER_M / dt;
    if (fabs(targetL) < 0.005f) { wantL = 0; integL = 0; }
    else {
      float err = targetL - measL;
      integL = constrain(integL + err * dt, -0.5f, 0.5f);
      wantL = feedForward(targetL) + (int)(KP * err + KI * integL);
    }
    if (fabs(targetR) < 0.005f) { wantR = 0; integR = 0; }
    else {
      float err = targetR - measR;
      integR = constrain(integR + err * dt, -0.5f, 0.5f);
      wantR = feedForward(targetR) + (int)(KP * err + KI * integR);
    }
  } else {
    wantL = feedForward(targetL);
    wantR = feedForward(targetR);
  }
  prevEncL = eL; prevEncR = eR;

  wantL = constrain(wantL, -255, 255);
  wantR = constrain(wantR, -255, 255);
  // a hard stop is applied immediately, everything else is slew-limited
  outL = (wantL == 0) ? 0 : slew(outL, wantL);
  outR = (wantR == 0) ? 0 : slew(outR, wantR);
  setMotor(0, outL, L_MOTOR_INVERT);
  setMotor(1, outR, R_MOTOR_INVERT);

  Serial.printf("E %ld %ld %lu\n", eL, eR, (unsigned long)now);
}
