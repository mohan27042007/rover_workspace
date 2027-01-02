/*
  rover_esp32_final.ino - the ONE firmware for the rover's ESP32.
  Wheels (2x BTS7960), arm (2 shoulder servos, 60 kg), bucket servo (40 kg),
  2 rear encoders. Board: "ESP32 Dev Module". No extra libraries needed.

  Made from:
    - wheels + directions: our wheels-up tested code (rover_arm_drive.ino,
      2026-12-28: left motors normal, RIGHT motors wired reversed)
    - arm + bucket: the friend's latest Wi-Fi sketch, logic unchanged
    - Pi serial protocol + encoders: rover_autonomy/firmware/rover_esp32.ino,
      unchanged, so the brain Pi's esp32_bridge works as before
    - pins: the pin map of 2026-12-31 (servos moved to 23 / 4 / 17)

  TWO WAYS TO CONTROL IT
  1. Laptop or phone browser (manual): join Wi-Fi "ROVER", open
     http://192.168.4.1, press ARM ON (the arm goes to its lowest safe angle, 30).
     Hold a button (or its key) to move, let go = it stops.
       W A S D or arrows = drive       F = arm up      R = arm down
       G = scoop                        B = dump        SPACE = stop everything
     While the page is open and connected it is in charge: wheel and arm
     commands from the Pi are ignored. Close the page -> the Pi is in charge.
  2. Brain Pi over USB serial, 115200 (autonomy). One command per line:
       V <left_mps> <right_mps>   wheel speeds (stop after 0.5 s of silence)
       P <left_pwm> <right_pwm>   raw PWM -255..255 (testing)
       C <ticks_per_m> <max_mps> <pwm_min> <kp> <ki> <closed_loop>
       S                          stop the wheels
       O                          ARM ON: the arm goes to ARM_LOWEST (30)
       K                          ARM OFF: glides to ARM_LOWEST, then the shoulders go limp
       A <deg>                    arm to ARM_LOWEST (30) .. 90 (up)
       B <deg>                    bucket servo to 20..160 (lower = scoop)
       X                          STOP: wheels off, arm and bucket freeze
     It sends:
       READY                      after boot
       E <left_ticks> <right_ticks> <millis>     50 Hz
       J <arm> <bucket> <arm_on> <moving> <manual>   10 Hz
     These commands can also be typed in the Arduino Serial Monitor
     ("Newline"), e.g. O, then A 30, then B 60.

  If the link to whoever is in charge is lost, the wheels stop at once and
  the drivers are switched off. The arm and bucket brake and HOLD where they
  are (no dropping a full bucket).
*/
#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_http_server.h>
#include <driver/gpio.h>
#include <soc/gpio_periph.h>
#include <soc/io_mux_reg.h>

// ---------- WiFi (manual control) ----------
const bool  USE_WIFI  = true;            // false = Pi serial only
const char* WIFI_NAME = "ROVER";
const char* WIFI_PASS = "rover1234";     // change this; 8+ characters

// ---------- Bucket (from the friend's sketch) ----------
const float BUCKET_START = 90;     // where it goes on the first command
const float MIN_ANGLE    = 20;     // the servo never goes past these two
const float MAX_ANGLE    = 160;
const float BUCKET_SPEED = 45;     // top speed, degrees/second
const float BUCKET_SMOOTH = 250;   // lower = gentler start and stop
const bool  SWAP_SCOOP_DUMP = false;  // true if G and B work backwards

// ---------- Arm, both shoulders (from the friend's sketch) ----------
// Each shoulder only ever uses its own 90 degrees:
//   left servo 0 to 90, right servo 90 to 180. The code never goes outside.
// If UP moves the arm down instead, swap the two numbers in BOTH lines.
const float LEFT_AT_BACK  = 90, LEFT_AT_UP  = 0;
const float RIGHT_AT_BACK = 90, RIGHT_AT_UP = 180;
const unsigned long RIGHT_START_DELAY = 700;  // ms after the left, so both
                                              // don't pull peak current together
// Lowest arm angle anything may command (ARM ON, ARM OFF, R, "A <deg>"). Below it
// the bucket digs into the sand with the rover on the ground and stalls the 60 kg
// shoulder servos (0 = fully back was only safe with the rover lifted). 2027-01-01.
// 15 -> 30 on 2027-01-02: at 30 the bucket is safely clear of the ground (rover landed).
const float ARM_LOWEST = 30;
const float ARM_SPEED = 30;         // top speed, degrees/second
const float ARM_SMOOTH = 120;       // lower = gentler start and stop

// Set to true ONLY if your shoulder servos are the 360 version that keeps
// spinning. Then the buttons set speed, not angle, and there are NO limits.
const bool SHOULDERS_ARE_360 = false;
const int  SPEED_360 = 120;         // 50 = slow, 400 = fast

const bool USE_LEFT_SHOULDER  = true;   // false = test the other one alone
const bool USE_RIGHT_SHOULDER = true;
const float LEFT_TRAVEL  = 180;         // total travel of each servo: 180 or 270
const float RIGHT_TRAVEL = 180;
const int RIGHT_TRIM = 0;               // found with the page's trim buttons

// ---------- Wheels: TESTED, do not change ----------
// Measured 2026-12-28 with the wheels lifted: the left motors are wired the
// normal way, the RIGHT motors are wired reversed. With these values all four
// directions were confirmed correct. (The friend's sketch had RIGHT = false,
// which is what mixed the directions up.)
const bool INVERT_LEFT  = false;
const bool INVERT_RIGHT = true;

// ---------- Pins (pin map 2026-12-31) ----------
const int L_RPWM = 25, L_LPWM = 26;     // left BTS7960
const int R_RPWM = 19, R_LPWM = 18;     // right BTS7960
const int EN_PIN = 27;                  // all four EN pins
const int LEFT_SHOULDER_PIN  = 23;
const int RIGHT_SHOULDER_PIN = 4;
const int BUCKET_PIN = 17;              // marked TX2. WROVER module: use 22.
const int L_ENC_A = 32, L_ENC_B = 33;   // rear left  C1, C2
const int R_ENC_A = 13, R_ENC_B = 14;   // rear right C1, C2
// GPIO 21 / 22 stay free for an IMU.

// ---------- Encoders (same counting as rover_esp32.ino) ----------
// Counts the A-channel edges only: robot.yaml's ticks_per_rev is calibrated
// for exactly this. Flip so forward motion gives increasing ticks.
const bool L_ENC_INVERT = false;
const bool R_ENC_INVERT = true;

// ---------- Pi drive defaults (the Pi overwrites them with C) ----------
float TICKS_PER_M = 4900.0;
float MAX_MPS     = 0.60;
int   PWM_MIN     = 60;
float KP          = 150.0;
float KI          = 300.0;
bool  CLOSED_LOOP = false;

const unsigned long PI_TIMEOUT_MS  = 500;   // no Pi command this long = stop
const unsigned long WEB_TIMEOUT_MS = 500;   // no page signal this long = stop
const int PWM_FREQ = 20000;                 // 20 kHz: silent, within BTS7960 limits
const int PWM_STEP = 12;                    // max PWM change per 20 ms (soft start)

// ---------- PWM (works on ESP32 Arduino core 2.x and 3.x) ----------
void pwmSetup(int pin, int ch, int freq, int bits) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(pin, freq, bits, ch);
#else
  ledcSetup(ch, freq, bits);
  ledcAttachPin(pin, ch);
#endif
}
void pwmWrite(int pin, int ch, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)ch;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(ch, duty);
#endif
}

// ---------- Set by the web page (another task), used by loop() ----------
volatile int webLeft = 0, webRight = 0;     // -255..255
volatile int bucketHold = 0;                // 1 scoop, -1 dump
volatile int armHold = 0;                   // 1 up, -1 down
volatile char webCommand = 0;               // o, t, y, z, x
volatile unsigned long lastWeb = 0;

// ---------- Set by the Pi ----------
float piLeft = 0, piRight = 0;              // m/s
int   piRawL = 0, piRawR = 0;
bool  piRaw = false;
unsigned long lastPi = 0;
char  piCommand = 0;                        // o or x, run by updateArm
float piArm = -1, piBucket = -1;            // -1 = no new target

// ---------- Encoders ----------
volatile long encL = 0, encR = 0;
long leftZero = 0, rightZero = 0;           // only for the page's display

void IRAM_ATTR isrL() {
  bool a = digitalRead(L_ENC_A), b = digitalRead(L_ENC_B);
  encL += ((a == b) ^ L_ENC_INVERT) ? 1 : -1;
}
void IRAM_ATTR isrR() {
  bool a = digitalRead(R_ENC_A), b = digitalRead(R_ENC_B);
  encR += ((a == b) ^ R_ENC_INVERT) ? 1 : -1;
}

long readEnc(volatile long& e) { noInterrupts(); long v = e; interrupts(); return v; }

// ---------- Motors ----------
int nowLeft = 0, nowRight = 0;              // -255..255, applied
float integL = 0, integR = 0;
long prevEncL = 0, prevEncR = 0;

void setMotors(int l, int r) {
  int a = INVERT_LEFT ? -l : l;
  int b = INVERT_RIGHT ? -r : r;
  pwmWrite(L_RPWM, 0, a > 0 ? a : 0);
  pwmWrite(L_LPWM, 1, a < 0 ? -a : 0);
  pwmWrite(R_RPWM, 2, b > 0 ? b : 0);
  pwmWrite(R_LPWM, 3, b < 0 ? -b : 0);
}

int ramp(int now, int want) {               // avoids current spikes
  if (want > now) return min(now + PWM_STEP, want);
  return max(now - PWM_STEP, want);
}

int feedForward(float v) {                  // m/s -> PWM, with dead band
  if (fabsf(v) < 0.005f) return 0;
  int pwm = PWM_MIN + (int)(fabsf(v) / MAX_MPS * (255 - PWM_MIN));
  pwm = constrain(pwm, 0, 255);
  return v > 0 ? pwm : -pwm;
}

int piWheel(float target, float meas, float& integ, float dt) {
  if (!CLOSED_LOOP) return feedForward(target);
  if (fabsf(target) < 0.005f) { integ = 0; return 0; }
  float err = target - meas;
  integ = constrain(integ + err * dt, -0.5f, 0.5f);
  return feedForward(target) + (int)(KP * err + KI * integ);
}

// ---------- Bucket and arm (friend's logic) ----------
float bucketNow = BUCKET_START, bucketTarget = BUCKET_START, bucketVel = 0;
float armNow = 0, armTarget = 0, armVel = 0;     // 0 = back, 90 = up
float armMin = 0, armMax = 90;
float parkedAt = -1;                        // -1 = not known
int trim = RIGHT_TRIM;
float leftDeg = 0, rightDeg = 0;            // where each servo is told to be
bool servoOn = false;                       // no pulses until first command
bool armOn = false;
unsigned long armOnTime = 0;
bool wasMoving = false;
bool armMoving = false;
Preferences memory;

uint32_t usToDuty(float us) { return (uint32_t)(us * 65536.0f / 20000.0f); }

void writeBucket(float angle) {
  pwmWrite(BUCKET_PIN, 4, usToDuty(500.0f + angle * 1900.0f / 180.0f));
}

bool armOffPending = false;                 // ARM OFF asked; still gliding back
void shouldersOff() {                       // no pulses = the servos go limp
  pwmWrite(LEFT_SHOULDER_PIN, 5, 0);
  pwmWrite(RIGHT_SHOULDER_PIN, 6, 0);
  armOn = false;
  armOffPending = false;
  armVel = 0;
}
void sendShoulders(float leftUs, float rightUs) {
  if (USE_LEFT_SHOULDER)
    pwmWrite(LEFT_SHOULDER_PIN, 5, usToDuty(constrain(leftUs, 500.0f, 2500.0f)));
  if (USE_RIGHT_SHOULDER && millis() - armOnTime >= RIGHT_START_DELAY)
    pwmWrite(RIGHT_SHOULDER_PIN, 6, usToDuty(constrain(rightUs, 500.0f, 2500.0f)));
}

// Servo angle (0-180) for an arm angle (0-90), kept inside that servo's range.
float shoulderAngle(float arm, float atBack, float atUp, int trimDeg) {
  float a = atBack + (atUp - atBack) * arm / 90.0f + trimDeg;
  return constrain(a, min(atBack, atUp), max(atBack, atUp));
}

// Trim uses up a little of the right servo's 90 degrees, so shorten the arm's
// travel to match. Otherwise the two servos would fight at the ends.
void updateLimits() {
  float t = RIGHT_AT_UP > RIGHT_AT_BACK ? trim : -trim;
  armMin = max(ARM_LOWEST, -t);
  armMax = min(90.0f, 90.0f - t);
  armTarget = constrain(armTarget, armMin, armMax);
}

// One small step towards target: speeds up gently, slows down before arriving.
float glide(float pos, float target, float& vel, float topSpeed, float accel, float dt) {
  float dist = target - pos;
  if (fabsf(dist) < 0.05f && fabsf(vel) < 5.0f) { vel = 0; return target; }
  float want = min(topSpeed, sqrtf(2 * accel * fabsf(dist)));
  if (dist < 0) want = -want;
  float change = want - vel;
  bool braking = want * vel > 0 && fabsf(want) < fabsf(vel);
  if (!braking) change = constrain(change, -accel * dt, accel * dt);
  vel += change;
  float move = vel * dt;
  if (move * dist > 0 && fabsf(move) >= fabsf(dist)) { vel = 0; return target; }
  return pos + move;
}

// Held: head for the limit. Let go: brake gently and stay there.
float holdTarget(int dir, float pos, float vel, float oldTarget, bool wasHeld,
                 float low, float high, float accel) {
  if (dir > 0) return high;
  if (dir < 0) return low;
  if (!wasHeld) return oldTarget;
  float t = pos + vel * fabsf(vel) / (2 * accel);
  return constrain(t, low, high);
}

void runShoulders360(int hold) {            // speed control, no position
  static float offset = 0;
  float want = hold * SPEED_360;
  if (want == 0) offset = 0;                // let go = stop at once
  else offset += constrain(want - offset, -8.0f, 8.0f);
  float dir = LEFT_AT_UP < LEFT_AT_BACK ? -1 : 1;
  sendShoulders(1500 + dir * offset, 1500 - dir * offset);
}

// web = the page is in charge. Otherwise the Pi's targets are used.
void updateArm(float dt, bool web) {
  static bool armWasHeld = false, bucketWasHeld = false;
  char cmd = 0;
  if (web) { cmd = webCommand; if (cmd) webCommand = 0; }
  if (piCommand) { if (!cmd || piCommand == 'x') cmd = piCommand; piCommand = 0; }

  if (cmd == 'o' && !armOn) {
    // Unpowered, the shoulders go limp and the arm falls back to rest, so a
    // saved position is out of date after every power-off (it made the arm
    // jump to 16 deg on 2026-12-31). Always start from ARM_LOWEST: from rest it
    // moves straight up to there (up, so never into the sand).
    armNow = armTarget = armMin;
    armVel = 0;
    armOnTime = millis();
    armOn = true;
    armOffPending = false;
  }
  if (cmd == 'k' && armOn) {                // ARM OFF: glide fully back first
    if (SHOULDERS_ARE_360) shouldersOff();
    else { armTarget = armMin; armOffPending = true; }
  }
  if (cmd == 'x') {                         // freeze where it is
    armVel = bucketVel = 0;
    armTarget = armNow;
    bucketTarget = bucketNow;
    armWasHeld = bucketWasHeld = false;
    piArm = piBucket = -1;
    armOffPending = false;                  // STOP also cancels ARM OFF
  }
  if (cmd == 't') { trim = max(trim - 1, -10); updateLimits(); }
  if (cmd == 'y') { trim = min(trim + 1, 10); updateLimits(); }
  if (cmd == 'z') { leftZero = readEnc(encL); rightZero = readEnc(encR); }

  // Pi targets: only when the page is not in charge
  if (!web && piBucket >= 0) {
    bucketTarget = constrain(piBucket, MIN_ANGLE, MAX_ANGLE);
    servoOn = true;
  }
  if (!web && piArm >= 0 && armOn && !SHOULDERS_ARE_360) {
    armTarget = constrain(piArm, armMin, armMax);
    armOffPending = false;                  // a new arm move cancels ARM OFF
  }
  piArm = piBucket = -1;

  int bh = web ? bucketHold : 0;
  int b = SWAP_SCOOP_DUMP ? bh : -bh;       // scoop lowers the angle
  if (b != 0) servoOn = true;
  bucketTarget = holdTarget(b, bucketNow, bucketVel, bucketTarget, bucketWasHeld,
                            MIN_ANGLE, MAX_ANGLE, BUCKET_SMOOTH);
  bucketWasHeld = b != 0;
  bucketNow = glide(bucketNow, bucketTarget, bucketVel, BUCKET_SPEED, BUCKET_SMOOTH, dt);
  if (servoOn) writeBucket(bucketNow);

  int a = web ? armHold : 0;
  if (armOn && SHOULDERS_ARE_360) {
    runShoulders360(a);
  } else if (armOn) {
    armTarget = holdTarget(a, armNow, armVel, armTarget, armWasHeld,
                           armMin, armMax, ARM_SMOOTH);
    armWasHeld = a != 0;
    armNow = glide(armNow, armTarget, armVel, ARM_SPEED, ARM_SMOOTH, dt);
    leftDeg = shoulderAngle(armNow, LEFT_AT_BACK, LEFT_AT_UP, 0);
    rightDeg = shoulderAngle(armNow, RIGHT_AT_BACK, RIGHT_AT_UP, trim);
    sendShoulders(1500 + (leftDeg - 90) * 2000 / LEFT_TRAVEL,
                  1500 + (rightDeg - 90) * 2000 / RIGHT_TRAVEL);
    // ARM OFF finishes once the arm is resting fully back
    if (armOffPending && armTarget <= armMin && armNow - armMin < 0.5f && fabsf(armVel) < 1.0f)
      shouldersOff();
  }

  // The servos can't report where they are, so remember it across restarts.
  // A restart in the middle of a move counts as "not known".
  bool moving = fabsf(armTarget - armNow) > 0.01f || fabsf(bucketTarget - bucketNow) > 0.01f;
  if (moving && !wasMoving && armOn) memory.putFloat("arm90", -1);
  if ((!moving && wasMoving) || cmd == 'o') {
    if (armOn && !SHOULDERS_ARE_360) memory.putFloat("arm90", armNow);
    if (servoOn) memory.putFloat("bucket", bucketNow);
  }
  wasMoving = armMoving = moving;
}

// ---------- Pin check ----------
// Reads back the pin itself, so this is what the servo wire really gets.
int measurePulse(int pin) {
  PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[pin]);
  gpio_num_t g = (gpio_num_t)pin;
  unsigned long t0 = micros();
  while (gpio_get_level(g))  if (micros() - t0 > 25000) return -1;   // stuck high
  while (!gpio_get_level(g)) if (micros() - t0 > 50000) return 0;    // no pulse
  unsigned long up = micros();
  while (gpio_get_level(g))  if (micros() - up > 25000) return -1;
  return (int)(micros() - up);
}

int describePin(char* out, size_t size, const char* name, int pin) {
  int us = measurePulse(pin);
  if (us > 0)  return snprintf(out, size, "%s (pin %d): sending %d us\n", name, pin, us);
  if (us == 0) return snprintf(out, size, "%s (pin %d): no pulses, not turned on yet\n", name, pin);
  return snprintf(out, size, "%s (pin %d): STUCK HIGH, check its wire\n", name, pin);
}

// ---------- Web page (friend's page; adds the "Pi is ignored" note) ----------
const char PAGE[] = R"HTML(<!DOCTYPE html><html><head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width">
<link rel="icon" href="data:,"><title>Rover</title><style>
body{font:17px system-ui;background:#15181c;color:#eee;max-width:560px;margin:16px auto;padding:0 14px}
button{font:inherit;touch-action:none;user-select:none;-webkit-user-select:none;padding:16px 8px;border:0;border-radius:8px;background:#2d6cdf;color:#fff}
button:active,.on{background:#1b9e5a}.g{display:grid;gap:8px;margin:12px 0}.two{grid-template-columns:1fr 1fr}.three{grid-template-columns:1fr 1fr 1fr}
#stop{background:#c62828;font-weight:bold}.sm{padding:8px 12px;background:#444}input{width:100%}#msg{color:#fc6}pre{white-space:pre-wrap}
</style></head><body><h2>Rover: <span id="s">connecting</span></h2>
<p style="color:#9ab">MANUAL: while this page is open, the Pi's commands are ignored. Close it to hand control back to the Pi.</p>
<div class="g two"><button data-b="o" id="o">ARM ON</button><button data-b="x" id="stop">STOP (Space)</button></div>
<div id="msg"></div>
<div class="g two"><button data-k="KeyF">ARM UP (F)</button><button data-k="KeyG">SCOOP (G)</button>
<button data-k="KeyR">ARM DOWN (R)</button><button data-k="KeyB">DUMP (B)</button></div>
<div class="g three"><span></span><button data-k="KeyW">FORWARD (W)</button><span></span>
<button data-k="KeyA">LEFT (A)</button><button data-k="KeyS">REVERSE (S)</button><button data-k="KeyD">RIGHT (D)</button></div>
Drive speed <span id="v">130</span><input id="p" type="range" min="60" max="255" value="130">
<p>Arm <b id="m">--</b> &nbsp; Bucket <b id="a">--</b>&deg;<br>Encoders: left <b id="el">--</b>, right <b id="er">--</b> <button class="sm" data-b="z">Zero</button></p>
<p>Right shoulder only: <button class="sm" data-b="t">&minus;1&deg;</button> <button class="sm" data-b="y">+1&deg;</button> trim <b id="t">--</b>
<button class="sm" id="ck">Check servo pins</button></p><pre id="co"></pre><script>
const $=i=>document.getElementById(i),k=new Set();let cmd='',busy=false,again=false;
const map={ArrowUp:'KeyW',ArrowDown:'KeyS',ArrowLeft:'KeyA',ArrowRight:'KeyD'};
const show=(c,v)=>document.querySelectorAll('[data-k]').forEach(b=>{if(c==null||b.dataset.k==c)b.classList.toggle('on',v)});
const clear=()=>{k.clear();show(null,false)};
const order=c=>{cmd=c;if(c=='x')clear();tick()};
const press=c=>{k.add(c);show(c,true);tick()},lift=c=>{if(k.delete(c)){show(c,false);tick()}};
onkeydown=e=>{const c=map[e.code]||e.code;if(e.ctrlKey||e.metaKey)return;
 if(c=='Space'){e.preventDefault();if(!e.repeat)order('x');return}
 if(/^Key[WASDFRGB]$/.test(c)){e.preventDefault();if(!e.repeat)press(c)}};
onkeyup=e=>lift(map[e.code]||e.code);
onblur=()=>{clear();tick()};
document.querySelectorAll('[data-b]').forEach(b=>b.onclick=()=>{order(b.dataset.b);b.blur()});
document.querySelectorAll('[data-k]').forEach(b=>{const c=b.dataset.k;
 b.onpointerdown=e=>{e.preventDefault();b.setPointerCapture(e.pointerId);press(c)};
 b.onpointerup=b.onpointercancel=b.onlostpointercapture=()=>lift(c);b.oncontextmenu=e=>e.preventDefault()});
$('p').oninput=()=>$('v').textContent=$('p').value;
$('p').onchange=()=>$('p').blur();
$('ck').onclick=async()=>{$('ck').blur();try{$('co').textContent=await(await fetch('/check',{cache:'no-store'})).text()}catch(e){$('co').textContent='No reply, try again'}};
const h=c=>k.has('Key'+c)?1:0;
const tick=async()=>{if(busy){again=true;return}if(document.hidden&&!k.size&&!cmd)return;busy=true;again=false;
 const f=h('W')-h('S'),t=h('D')-h('A'),p=+$('p').value,c=cmd;cmd='';
 const m=x=>Math.max(-1,Math.min(1,x))*p;
 const ac=new AbortController(),to=setTimeout(()=>ac.abort(),400);
 try{const r=await fetch(`/c?l=${m(f+t)}&r=${m(f-t)}&j=${h('G')-h('B')}&k=${h('F')-h('R')}&b=${c||'n'}`,{signal:ac.signal,cache:'no-store'});
  const d=(await r.text()).split(',');const on=d[2]=='1',full=d[9]=='1';
  $('a').textContent=d[0];$('t').textContent=d[5];$('el').textContent=d[6];$('er').textContent=d[7];
  $('m').textContent=!on?'OFF':full?'on (360 mode)':`${d[1]}\u00b0${d[8]=='1'?' (limit)':''} [servos ${d[3]}, ${d[4]}]`;
  $('o').textContent=on?'ARM IS ON':'ARM ON';
  $('msg').textContent=on?'':full?'Arm is off. Press ARM ON.':d[10]<0?'Arm is off. Put it fully back, support it, then press ARM ON.':`Arm is off. It was parked at ${d[10]}\u00b0. If it has not been moved, press ARM ON.`;
  $('s').textContent='connected';$('s').style.color='#6d6'}
 catch(e){if(c&&!cmd)cmd=c=='x'?c:'';again=false;$('s').textContent='NO SIGNAL';$('s').style.color='#f66'}
 clearTimeout(to);busy=false;if(again)tick()};
setInterval(tick,80);
</script></body></html>)HTML";

esp_err_t sendPage(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, PAGE, strlen(PAGE));
}

int readInt(const char* q, const char* key, int limit) {
  char v[8];
  if (httpd_query_key_value(q, key, v, sizeof(v)) != ESP_OK) return 0;
  return constrain(atoi(v), -limit, limit);
}

esp_err_t onCommand(httpd_req_t* req) {
  char q[80], b[4];
  if (httpd_req_get_url_query_str(req, q, sizeof(q)) == ESP_OK) {
    webLeft    = readInt(q, "l", 255);
    webRight   = readInt(q, "r", 255);
    bucketHold = readInt(q, "j", 1);
    armHold    = readInt(q, "k", 1);
    if (httpd_query_key_value(q, "b", b, sizeof(b)) == ESP_OK && b[0] != 'n')
      webCommand = b[0];
    lastWeb = millis();
  }
  char out[120];
  bool atLimit = armNow <= armMin || armNow >= armMax;
  snprintf(out, sizeof(out), "%d,%d,%d,%d,%d,%d,%ld,%ld,%d,%d,%d",
           (int)lroundf(bucketNow), (int)lroundf(armNow), armOn ? 1 : 0,
           (int)lroundf(leftDeg), (int)lroundf(rightDeg), trim,
           readEnc(encL) - leftZero, readEnc(encR) - rightZero,
           atLimit ? 1 : 0, SHOULDERS_ARE_360 ? 1 : 0, (int)lroundf(parkedAt));
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, out, strlen(out));
}

esp_err_t onCheck(httpd_req_t* req) {
  char out[240];
  int n = describePin(out, sizeof(out), "Left shoulder", LEFT_SHOULDER_PIN);
  n += describePin(out + n, sizeof(out) - n, "Right shoulder", RIGHT_SHOULDER_PIN);
  describePin(out + n, sizeof(out) - n, "Bucket", BUCKET_PIN);
  httpd_resp_set_type(req, "text/plain");
  return httpd_resp_send(req, out, strlen(out));
}

void addPage(httpd_handle_t server, const char* uri, esp_err_t (*handler)(httpd_req_t*)) {
  httpd_uri_t u = {};
  u.uri = uri;
  u.method = HTTP_GET;
  u.handler = handler;
  httpd_register_uri_handler(server, &u);
}

void startServer() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  cfg.lru_purge_enable = true;
  httpd_handle_t server = NULL;
  if (httpd_start(&server, &cfg) != ESP_OK) {
    Serial.println("Web server failed to start");
    return;
  }
  addPage(server, "/", sendPage);
  addPage(server, "/c", onCommand);
  addPage(server, "/check", onCheck);
}

// ---------- Pi serial ----------
char lineBuf[96];
int  lineLen = 0;

void handleLine(char* line) {
  char* p = line;
  while (*p == ' ') p++;
  char c = *p++;
  switch (c) {
    case 'V': piLeft = strtof(p, &p); piRight = strtof(p, &p);
              piRaw = false; lastPi = millis(); break;
    case 'P': piRawL = (int)strtol(p, &p, 10); piRawR = (int)strtol(p, &p, 10);
              piRaw = true; lastPi = millis(); break;
    case 'S': piLeft = piRight = 0; piRawL = piRawR = 0; piRaw = false; break;
    case 'C': {
      float tpm = strtof(p, &p), mx = strtof(p, &p);
      int pmn = (int)strtol(p, &p, 10);
      float kp = strtof(p, &p), ki = strtof(p, &p);
      int cl = (int)strtol(p, &p, 10);
      if (tpm > 0) TICKS_PER_M = tpm;
      if (mx > 0)  MAX_MPS = mx;
      PWM_MIN = constrain(pmn, 0, 200);
      KP = kp; KI = ki;
      CLOSED_LOOP = cl == 1;
      integL = integR = 0;
      Serial.printf("CFG tpm=%.1f max=%.2f pwm_min=%d kp=%.1f ki=%.1f closed=%d\n",
                    TICKS_PER_M, MAX_MPS, PWM_MIN, KP, KI, CLOSED_LOOP);
      break;
    }
    case 'O': piCommand = 'o'; break;
    case 'K': piCommand = 'k'; break;
    case 'X': piCommand = 'x'; piLeft = piRight = 0; piRawL = piRawR = 0;
              piRaw = false; lastPi = 0; break;
    case 'A': { float v = strtof(p, &p); if (v >= 0) piArm = v; break; }
    case 'B': { float v = strtof(p, &p); if (v >= 0) piBucket = v; break; }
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
      lineLen = 0;                          // overflow: drop the line
    }
  }
}

// ---------- Main ----------
void setup() {
  pinMode(EN_PIN, OUTPUT);
  digitalWrite(EN_PIN, LOW);                // drivers off while booting
  Serial.begin(115200);

  pwmSetup(L_RPWM, 0, PWM_FREQ, 8);
  pwmSetup(L_LPWM, 1, PWM_FREQ, 8);
  pwmSetup(R_RPWM, 2, PWM_FREQ, 8);
  pwmSetup(R_LPWM, 3, PWM_FREQ, 8);
  pwmSetup(BUCKET_PIN, 4, 50, 16);
  pwmSetup(LEFT_SHOULDER_PIN, 5, 50, 16);
  pwmSetup(RIGHT_SHOULDER_PIN, 6, 50, 16);
  setMotors(0, 0);

  pinMode(L_ENC_A, INPUT_PULLUP); pinMode(L_ENC_B, INPUT_PULLUP);
  pinMode(R_ENC_A, INPUT_PULLUP); pinMode(R_ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), isrL, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), isrR, CHANGE);

  memory.begin("rover", false);
  updateLimits();
  parkedAt = memory.getFloat("arm90", -1);
  float b = memory.getFloat("bucket", BUCKET_START);
  bucketNow = bucketTarget = constrain(b, MIN_ANGLE, MAX_ANGLE);

  if (USE_WIFI) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_NAME, WIFI_PASS);
    WiFi.setSleep(false);
    startServer();
  }
  Serial.println("READY");
}

void loop() {
  readSerial();

  static unsigned long lastRun = 0, lastJ = 0;
  unsigned long now = millis();
  if (now - lastRun < 20) { delay(1); return; }
  float dt = min((now - lastRun) / 1000.0f, 0.05f);
  lastRun = now;

  unsigned long seenWeb = lastWeb;          // read before millis()
  bool web = USE_WIFI && seenWeb != 0 && millis() - seenWeb < WEB_TIMEOUT_MS;
  bool pi  = lastPi != 0 && now - lastPi < PI_TIMEOUT_MS;

  long eL = readEnc(encL), eR = readEnc(encR);
  float measL = (eL - prevEncL) / TICKS_PER_M / dt;
  float measR = (eR - prevEncR) / TICKS_PER_M / dt;
  prevEncL = eL; prevEncR = eR;

  bool stopNow = web && webCommand == 'x';
  int wantL = 0, wantR = 0;
  if (web) {
    wantL = webLeft; wantR = webRight;
    integL = integR = 0;
  } else if (pi && piRaw) {
    wantL = piRawL; wantR = piRawR;
  } else if (pi) {
    wantL = piWheel(piLeft, measL, integL, dt);
    wantR = piWheel(piRight, measR, integR, dt);
  } else {
    integL = integR = 0;
  }
  wantL = constrain(wantL, -255, 255);
  wantR = constrain(wantR, -255, 255);

  if (!web && !pi) {                        // nobody in charge: stop now
    nowLeft = nowRight = 0;
    armHold = bucketHold = 0;
  } else if (stopNow) {                     // STOP pressed: no ramp-down
    nowLeft = nowRight = 0;
  } else {
    nowLeft  = ramp(nowLeft, wantL);
    nowRight = ramp(nowRight, wantR);
  }
  setMotors(nowLeft, nowRight);
  digitalWrite(EN_PIN, (web || pi) ? HIGH : LOW);
  updateArm(dt, web);

  Serial.printf("E %ld %ld %lu\n", eL, eR, now);
  if (now - lastJ >= 100) {
    lastJ = now;
    Serial.printf("J %.1f %.1f %d %d %d\n", armNow, bucketNow, armOn ? 1 : 0,
                  armMoving ? 1 : 0, web ? 1 : 0);
  }
}
