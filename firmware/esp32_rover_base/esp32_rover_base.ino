/*
  esp32_rover_base.ino  -  ESP32 low-level controller, USB-serial link to the Raspberry Pi
  -------------------------------------------------------------------------------------
  Talks to teleop_ws/src/wifi_bridge (launch with esp32_transport:=serial).
  One message per line, '\n' terminated, 115200 baud:

    Pi -> ESP32 : M<left>_<right>      motor PWM -255..255          e.g. "M-127_-127"
    ESP32 -> Pi : E:<-right>:<left>    encoder counts, 50 Hz (legacy order the current
                                       wifi_bridge expects - see LEGACY_ENCODER_ORDER)
                  I:<ax>:<ay>:<az>:<gx>:<gy>:<gz>:<qw>:<qx>:<qy>:<qz>
                                       raw MPU6050 (+-2 g, +-250 deg/s, gyro bias removed)
                                       + orientation quaternion (50 Hz)
                  #...                 info lines (ignored by the Pi)

  Safety: no valid M line for 500 ms -> both sides stop (covers Pi crash / cable pulled).
  WiFi and Bluetooth are switched OFF.

  Hardware assumed: 2 motor drivers (each drives the 2 wheels of one side in parallel),
  1 quadrature encoder per side, MPU6050 on I2C (SDA 21, SCL 22). Set the pins below.
  Keep the robot STILL for ~1 s after power-up / after the Pi opens the port (gyro calibration).
*/
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <math.h>
#include "soc/gpio_reg.h"
#if __has_include("esp_arduino_version.h")
#include "esp_arduino_version.h"
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 1
#endif

// ============================== USER CONFIG ==============================
#define SERIAL_BAUD      115200
#define CMD_TIMEOUT_MS   500      // stop motors if no M line for this long
#define TELEMETRY_MS     20       // 50 Hz E: and I: lines

// Motor driver type - pick ONE:
#define DRIVER_DIR_PWM   1        // DIR pin + PWM pin per side (Cytron MD10C / MDD10A, ...)
#define DRIVER_BTS7960   2        // RPWM (forward) + LPWM (reverse) per side, R_EN/L_EN tied to 3.3 V
#define DRIVER_L298N     3        // IN1 + IN2 + EN(PWM) per side
#define DRIVER_TYPE      DRIVER_DIR_PWM

// Left side (both left wheels)       DIR_PWM      BTS7960     L298N
#define L_PWM_PIN   25            //  PWM          RPWM        EN
#define L_DIR_PIN   26            //  DIR          LPWM        IN1
#define L_DIR2_PIN  27            //  -            -           IN2
// Right side (both right wheels)
#define R_PWM_PIN   32
#define R_DIR_PIN   33
#define R_DIR2_PIN  4

#define INVERT_LEFT_MOTOR   false  // flip if "w" spins this side backwards
#define INVERT_RIGHT_MOTOR  false

// Encoders: channel A + B per side. Must be GPIO < 32 (fast ISR read).
// GPIO 34-39 have NO internal pull-ups - avoid them for open-collector encoders.
#define L_ENC_A  18
#define L_ENC_B  19
#define R_ENC_A  23
#define R_ENC_B  13
#define INVERT_LEFT_ENC   false    // flip so that driving forward makes the count go UP
#define INVERT_RIGHT_ENC  false

// The current wifi_bridge was tuned for the OLD firmware and un-crosses the encoders itself
// ("CROSS-WIRE FIX" in update_odometry): it reads E:<a>:<b> as left = b, right = -a.
// 1 = send "E:<-right>:<left>" so the bridge works unchanged. 0 = plain "E:<left>:<right>"
// (only if you also remove the swap in wifi_bridge).
#define LEGACY_ENCODER_ORDER  1
// Note: the bridge also sends NEGATIVE PWM for forward (old wiring). Set INVERT_*_MOTOR so
// that "M-80_-80" drives the robot FORWARD.

// MPU6050
#define I2C_SDA   21
#define I2C_SCL   22
#define MPU_ADDR  0x68             // 0x69 if AD0 is pulled high

#define PWM_FREQ  20000            // 20 kHz: silent, fine for most drivers (L298N: try 1000)
#define PWM_BITS  8                // 0..255 duty = the Pi's PWM range
// =========================================================================

// Types must come before the first function: the Arduino builder inserts
// function prototypes there, and they need to know `Side`.
struct Side {
  uint8_t pwmPin, dirPin, dir2Pin, chA, chB;
  bool invert;
};
static const Side LEFT  = {L_PWM_PIN, L_DIR_PIN, L_DIR2_PIN, 0, 1, INVERT_LEFT_MOTOR};
static const Side RIGHT = {R_PWM_PIN, R_DIR_PIN, R_DIR2_PIN, 2, 3, INVERT_RIGHT_MOTOR};

// ---------------- PWM (works on ESP32 Arduino core 1.x/2.x and 3.x) ----------------
static void pwmAttach(uint8_t pin, uint8_t channel) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcAttach(pin, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(channel, PWM_FREQ, PWM_BITS);
  ledcAttachPin(pin, channel);
#endif
}

static void pwmWrite(uint8_t pin, uint8_t channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

// ---------------- Motors ----------------

static void setupSide(const Side &s) {
#if DRIVER_TYPE == DRIVER_BTS7960
  pwmAttach(s.pwmPin, s.chA);
  pwmAttach(s.dirPin, s.chB);
#elif DRIVER_TYPE == DRIVER_L298N
  pinMode(s.dirPin, OUTPUT);
  pinMode(s.dir2Pin, OUTPUT);
  pwmAttach(s.pwmPin, s.chA);
#else
  pinMode(s.dirPin, OUTPUT);
  pwmAttach(s.pwmPin, s.chA);
#endif
}

static void driveSide(const Side &s, long cmd) {
  cmd = constrain(cmd, -255L, 255L);
  if (s.invert) cmd = -cmd;
  uint32_t duty = (uint32_t)labs(cmd);
#if DRIVER_TYPE == DRIVER_BTS7960
  if (cmd >= 0) { pwmWrite(s.dirPin, s.chB, 0);  pwmWrite(s.pwmPin, s.chA, duty); }   // never both on
  else          { pwmWrite(s.pwmPin, s.chA, 0);  pwmWrite(s.dirPin, s.chB, duty); }
#elif DRIVER_TYPE == DRIVER_L298N
  digitalWrite(s.dirPin,  cmd > 0 ? HIGH : LOW);
  digitalWrite(s.dir2Pin, cmd < 0 ? HIGH : LOW);
  pwmWrite(s.pwmPin, s.chA, duty);
#else
  digitalWrite(s.dirPin, cmd >= 0 ? HIGH : LOW);
  pwmWrite(s.pwmPin, s.chA, duty);
#endif
}

static void stopMotors() {
  driveSide(LEFT, 0);
  driveSide(RIGHT, 0);
}

// ---------------- Encoders (x2 decoding: every edge of channel A) ----------------
static volatile int32_t encLeft = 0, encRight = 0;
static portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

static inline int IRAM_ATTR fastRead(uint8_t pin) {   // IRAM-safe GPIO read, pins 0..31
  return (REG_READ(GPIO_IN_REG) >> pin) & 1;
}

static void IRAM_ATTR isrLeft() {
  int step = (fastRead(L_ENC_A) == fastRead(L_ENC_B)) ? 1 : -1;
  portENTER_CRITICAL_ISR(&encMux);
  encLeft += INVERT_LEFT_ENC ? -step : step;
  portEXIT_CRITICAL_ISR(&encMux);
}

static void IRAM_ATTR isrRight() {
  int step = (fastRead(R_ENC_A) == fastRead(R_ENC_B)) ? 1 : -1;
  portENTER_CRITICAL_ISR(&encMux);
  encRight += INVERT_RIGHT_ENC ? -step : step;
  portEXIT_CRITICAL_ISR(&encMux);
}

// ---------------- MPU6050 + orientation filter ----------------
static bool mpuOk = false;
static float biasGx = 0, biasGy = 0, biasGz = 0;           // raw LSB
static float roll = 0, pitch = 0, yaw = 0;                 // rad
static uint32_t lastImuUs = 0;

static bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// v = ax, ay, az, temp, gx, gy, gz (raw)
static bool mpuRead(int16_t v[7]) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) return false;
  for (int i = 0; i < 7; i++) {
    uint8_t hi = Wire.read();          // two statements: evaluation order matters
    uint8_t lo = Wire.read();
    v[i] = (int16_t)((hi << 8) | lo);
  }
  return true;
}

static bool mpuSetup() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  if (!mpuWrite(0x6B, 0x00)) return false;   // wake up
  mpuWrite(0x1A, 0x03);                      // DLPF ~44 Hz
  mpuWrite(0x1B, 0x00);                      // gyro  +-250 deg/s -> 131 LSB/(deg/s)
  mpuWrite(0x1C, 0x00);                      // accel +-2 g       -> 16384 LSB/g
  delay(100);

  // Gyro bias: robot must be still
  const int N = 500;
  double sx = 0, sy = 0, sz = 0;
  int16_t v[7];
  int got = 0;
  for (int i = 0; i < N; i++) {
    if (mpuRead(v)) { sx += v[4]; sy += v[5]; sz += v[6]; got++; }
    delay(2);
  }
  if (got < N / 2) return false;
  biasGx = sx / got; biasGy = sy / got; biasGz = sz / got;
  lastImuUs = micros();
  return true;
}

// Complementary filter: roll/pitch from gravity + gyro, yaw = integrated gyro (no compass - rules!)
static void imuUpdateAndSend() {
  int16_t v[7];
  if (!mpuRead(v)) {
    static uint32_t lastWarn = 0;
    if (millis() - lastWarn > 1000) { Serial.println("#imu_read_error"); lastWarn = millis(); }
    return;
  }
  uint32_t now = micros();
  float dt = (now - lastImuUs) * 1e-6f;
  lastImuUs = now;
  if (dt <= 0 || dt > 0.2f) dt = TELEMETRY_MS * 1e-3f;

  float gx = v[4] - biasGx, gy = v[5] - biasGy, gz = v[6] - biasGz;   // raw LSB, bias removed
  const float LSB2RAD = (PI / 180.0f) / 131.0f;
  float ax = v[0], ay = v[1], az = v[2];

  float accRoll  = atan2f(ay, az);
  float accPitch = atan2f(-ax, sqrtf(ay * ay + az * az));
  const float K = 0.98f;
  roll  = K * (roll  + gx * LSB2RAD * dt) + (1 - K) * accRoll;
  pitch = K * (pitch + gy * LSB2RAD * dt) + (1 - K) * accPitch;
  yaw  += gz * LSB2RAD * dt;
  if (yaw > PI) yaw -= 2 * PI;
  if (yaw < -PI) yaw += 2 * PI;

  float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
  float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f);
  float qw = cr * cp * cy + sr * sp * sy;
  float qx = sr * cp * cy - cr * sp * sy;
  float qy = cr * sp * cy + sr * cp * sy;
  float qz = cr * cp * sy - sr * sp * cy;

  Serial.printf("I:%d:%d:%d:%d:%d:%d:%.4f:%.4f:%.4f:%.4f\n",
                v[0], v[1], v[2], (int)lroundf(gx), (int)lroundf(gy), (int)lroundf(gz),
                qw, qx, qy, qz);
}

// ---------------- Serial command parser ----------------
static uint32_t lastCmdMs = 0;
static bool motorsStopped = true;
static char lineBuf[40];
static uint8_t lineLen = 0;

static void handleLine(char *s) {
  if (s[0] == 'M') {                         // M<left>_<right>
    char *end;
    long l = strtol(s + 1, &end, 10);
    if (end == s + 1 || *end != '_') return;
    char *start = end + 1;
    long r = strtol(start, &end, 10);
    if (end == start || *end != '\0') return;
    driveSide(LEFT, l);
    driveSide(RIGHT, r);
    lastCmdMs = millis();
    motorsStopped = (l == 0 && r == 0);
  }
  // Add more commands here later (e.g. arm/bucket "A<joint>_<bucket>")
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
      lineLen = 0;                           // garbage / overflow: drop the line
    }
  }
}

// ---------------- setup / loop ----------------
void setup() {
  // Motors first, so they are stopped as early as possible after reset
  setupSide(LEFT);
  setupSide(RIGHT);
  stopMotors();

  WiFi.mode(WIFI_OFF);                       // motor link is USB now; save power + 2.4 GHz airtime
  btStop();

  Serial.begin(SERIAL_BAUD);

  pinMode(L_ENC_A, INPUT_PULLUP);
  pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP);
  pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrLeft, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrRight, CHANGE);

  Serial.println("#esp32_rover_base: calibrating gyro, keep the robot still...");
  mpuOk = mpuSetup();
  Serial.println(mpuOk ? "#imu ok" : "#imu NOT found - check wiring / MPU_ADDR");
  Serial.println("#ready");
}

void loop() {
  readSerial();

  // Watchdog: Pi silent -> stop
  if (!motorsStopped && millis() - lastCmdMs > CMD_TIMEOUT_MS) {
    stopMotors();
    motorsStopped = true;
    Serial.println("#watchdog stop");
  }

  static uint32_t lastTx = 0;
  if (millis() - lastTx >= TELEMETRY_MS) {
    lastTx = millis();
    int32_t l, r;
    portENTER_CRITICAL(&encMux);
    l = encLeft;
    r = encRight;
    portEXIT_CRITICAL(&encMux);
#if LEGACY_ENCODER_ORDER
    Serial.printf("E:%ld:%ld\n", -(long)r, (long)l);
#else
    Serial.printf("E:%ld:%ld\n", (long)l, (long)r);
#endif
    if (mpuOk) imuUpdateAndSend();
  }
}
