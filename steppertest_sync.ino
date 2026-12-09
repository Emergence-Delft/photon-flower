// Photon flower – stepper control: SYNCED, SEPARATE or LOOP mode via USB (115200 baud)
// ESP32-S3 DevKitC-1 (ESP32-S3-WROOM-1 N16R8) + 2x TMC2209 (S2209 V4.0 on STEPPER Driver boards, 1/8 microstepping), TR8x2 lead screws (2 mm per revolution).
// Both motors drive the SAME slider.
// Wiring (ESP32-S3 since 2026-12-09, see WIRING.md):
//   motor 1: STEP 4,  DIR 5,  EN 6
//   motor 2: STEP 15, DIR 16, EN 17
//   Don't use: 19/20 (native USB), 0/3/45/46 (boot pins), 26-32 (flash), 35-37 (octal PSRAM on N16R8),
//   43/44 (UART0 = COM port), 48 (on-board RGB LED).
// Arduino IDE: board "ESP32S3 Dev Module", Flash Size 16MB, PSRAM "OPI PSRAM".
//   USB port (native):  Tools -> USB CDC On Boot = Enabled.   COM/UART port: USB CDC On Boot = Disabled.
// Control: open "steppertest_control.html" in Chrome or Edge and click "Connect",
// or type the commands below in the Serial Monitor (line ending "Newline").
//
// Modes:
//   SYNCED   (1) – one speed, one ramp, one step generator for both motors.
//   SEPARATE (0) – each motor its own speed and ramp.
//   LOOP     (2) – synced; the slider moves back and forth between two positions,
//                  with a set time per loop, optional pause at the ends and run time.
// Switching mode first ramps both motors to 0; the new mode starts once both are stopped.
//
// End stops (on by default; 'endstops 0' turns them off): mechanical switch modules, 3-pin G/V/S.
//   MIN (bottom / 0 mm end): S -> GPIO 1      MAX (top end): S -> GPIO 2      G -> GND, V not connected.
//   Internal pull-ups. 'home' finds MIN and sets 0 mm there; 'measure' then finds MAX and sets the travel.
//   A triggered switch blocks any step towards it (checked in the step interrupt).
//   Without end stops, 0 mm = where the slider was at power-up or at 'zero'.
// In LOOP mode (and goto) the slider stays inside [margin, travel - margin].
//
// LED strip: 12 V WS2815-type (pads 12V / DI / FI / GND), data on GPIO 38 via 330 Ohm. Solid white.
//   Needs the "Adafruit NeoPixel" library (Library Manager).
//
// Driver diagnostics (optional, enable with 'diag 1'): TMC2209 (S2209 V4.0 modules) UART on the UA (PDN_UART) pin.
//   Motor 1 driver: ESP TX GPIO 10 -> 1 kOhm -> UA,  ESP RX GPIO 11 -> UA directly
//   Motor 2 driver: ESP TX GPIO 12 -> 1 kOhm -> UA,  ESP RX GPIO 13 -> UA directly
//   Read only (DRV_STATUS, GSTAT): open coil, short to ground, overheating, supply lost, coil current.
//
// Commands (one per line):
//   mode <0|1|2>          0 = separate, 1 = synced, 2 = loop   ('sync <0|1>' also works)
//   speed <rpm>           speed for both motors (synced/separate); negative = reverse, 0 = stop
//   speed <1|2> <rpm>     speed for one motor (separate mode only)
//   loop <from> <length> <loop_s> [pause_s] [run_min]
//                         loop settings: start position (mm), length (mm), time for one
//                         back-and-forth (s), pause at each end (s), total run time (min, 0 = forever)
//   loopspeed <rpm>       set the loop speed directly (0 = use the loop time instead); applies immediately
//   go                    start the loop (loop mode)
//   stop                  stop smoothly          estop   stop immediately
//   goto <mm>             move to a position and stop (synced/loop mode, within the margins)
//   jog <mm>              move by a distance, IGNORING the margins (to find the start)
//   zero                  "the slider is at 0 mm now"
//   travel <mm>           usable screw travel        margin <mm>   leeway kept at each end
//   en <0|1>              drivers off/on            accel <rpm/s> ramp rate
//   invert <1|2> <0|1>    flip one motor's direction (if moving: ramps down first, then flips)
//   endstops <0|1>        use the end stops    esinvert <0|1>  1 = switch reads LOW when pressed
//   home                  find the MIN switch, set 0 mm there    measure   home, then find MAX = travel
//   diag <0|1>            read the drivers over UART
//   light <0..100>        LED strip brightness in % (0 = off), solid white
//   leds <count>          number of LEDs on the strip
//   hb                    heartbeat from the control page; missing for 1.5 s -> emergency stop
// Replies: OK = done, E <text> = error, W <text> = warning, I <text> = info.
// Every 100 ms the ESP32 sends a status line: S {json}
// Settings (accel, travel, margin, loop settings) are remembered after power-off.

#include "esp_system.h"
#include <Preferences.h>
#include <Adafruit_NeoPixel.h>

const float STEPS_PER_REV = 1600;   // 200 x 8 microsteps
const float MM_PER_REV = 2.0f;      // TR8x2
const float STEPS_PER_MM = STEPS_PER_REV / MM_PER_REV;
const float MAX_RPM = 300;               // matches the page sliders (±300 rpm)
const uint32_t TICK_HZ = 40000;

// Settings (saved in flash)
float accelRpmS = 30;     // rpm per second
float travelMm  = 480;    // usable travel on the 500 mm screw – 'Measure travel' sets the exact value
float marginMm  = 5;      // leeway at each end
float loopFrom  = 5;      // mm
float loopLen   = 30;     // mm
float loopTime  = 40;     // s for one back-and-forth
float loopPause = 0;      // s at each end
float loopRunMin = 0;     // min, 0 = forever
float loopRpm = 0;        // fixed loop speed in rpm; 0 = speed follows from loopTime
Preferences prefs;

struct Motor {
  uint8_t stepPin, dirPin, enPin;
  bool invert;                 // flip this motor's direction
  volatile int32_t speed;      // steps/s (shared with interrupt)
  volatile int32_t position;   // steps   (shared with interrupt)
  uint32_t acc;
  bool stepHigh;
  int8_t dirState;
  float current;               // steps/s, with ramping
  float target;                // desired speed, steps/s
};

Motor motors[2] = {
  {4, 5, 6, false},       // motor 1: STEP, DIR, EN
  {15, 16, 17, false},    // motor 2: STEP, DIR, EN
};

volatile int8_t mode = 1;         // 0 separate, 1 synced, 2 loop
int8_t pendingMode = -1;          // applied once stopped
volatile uint8_t dirDirty = 3;     // bit per motor: re-write its DIR pin on the next step (after invert/mode change)
int8_t pendingInv[2] = {-1, -1};  // 'invert' sent while moving: applied once stopped
// Position moves (synced generator only): the ISR never steps past isrTarget
volatile bool useTarget = false;
volatile int32_t isrTarget = 0;
// Loop mode safe range: the ISR never steps further outside [loLim, hiLim] (except jog)
volatile bool useLimits = false;
volatile int32_t loLim = 0, hiLim = 0;

// Position move / loop state
enum MoveKind { MV_NONE, MV_GOTO, MV_JOG, MV_LOOP };
MoveKind moveKind = MV_NONE;
int32_t moveTarget = 0;           // steps
float moveVmax = 0;               // steps/s
enum LoopPhase { LP_IDLE, LP_APPROACH, LP_OUT, LP_BACK, LP_PAUSE_END, LP_PAUSE_START, LP_FINISH };
LoopPhase lp = LP_IDLE;
uint32_t pauseUntil = 0, loopStartMs = 0, cycleStartMs = 0;
uint32_t loopCycles = 0;
float lastCycleS = 0;

bool driversOn = true;

// ---------- End stops ----------
const uint8_t ES_MIN_PIN = 1, ES_MAX_PIN = 2;
bool esEnabled = true;             // saved; on by default
bool esPressedLow = false;         // saved; false = pressed reads HIGH (NC switch, broken wire = "pressed" = safe)
volatile bool esActive = false;    // used by the ISR (enabled and not paused)
volatile bool esMinHit = false, esMaxHit = false;
bool homed = false;
enum HomeState { HS_IDLE, HS_CLEAR, HS_FAST, HS_BACK, HS_SLOW, HS_M_FAST, HS_M_BACK, HS_M_SLOW, HS_PARK };
HomeState hs = HS_IDLE;
bool measureAfterHome = false;
int32_t seekStart = 0;
const char* homeName() {
  switch (hs) { case HS_IDLE: return homed ? "homed" : "not homed"; case HS_M_FAST: case HS_M_BACK: case HS_M_SLOW: return "measuring";
                case HS_PARK: return "parking"; default: return "homing"; }
}

// ---------- LED strip (solid white) ----------
const uint8_t LED_PIN = 38;
uint16_t ledCount = 60;            // saved; set the real number with 'leds <n>'
float lightPct = 100;              // saved; 0 = off
Adafruit_NeoPixel strip(300, LED_PIN, NEO_GRB + NEO_KHZ800);   // buffer for up to 300 LEDs
void showLight() {
  uint8_t v = (uint8_t)lroundf(constrain(lightPct, 0.0f, 100.0f) * 2.55f);
  strip.clear();
  for (uint16_t i = 0; i < ledCount && i < 300; i++) strip.setPixelColor(i, strip.Color(v, v, v));
  strip.show();                    // only sent when something changes
}

// ---------- Driver diagnostics (TMC2209 UART, read only) ----------
const uint8_t NO_PIN = 255;
const uint8_t DRV_TX[2] = {10, 12}, DRV_RX[2] = {11, 13};
bool diagEnabled = false;          // saved
struct DrvDiag { bool answered; uint32_t drvStatus, gstat; uint32_t lastOk; };
DrvDiag diag[2] = {};
hw_timer_t* timer = nullptr;
uint32_t lastHb = 0;
bool hbActive = false;

float rpmToSteps(float rpm) { return rpm * STEPS_PER_REV / 60.0f; }
int32_t mmToSteps(float mm) { return (int32_t)lroundf(mm * STEPS_PER_MM); }
float stepsToMm(int32_t s) { return s / STEPS_PER_MM; }
const char* modeName(int m) { return m == 0 ? "SEPARATE" : m == 1 ? "SYNCED" : "LOOP"; }
const char* phaseName() {
  switch (lp) {
    case LP_APPROACH: return "to start";
    case LP_OUT: return "out";
    case LP_BACK: return "back";
    case LP_PAUSE_END: case LP_PAUSE_START: return "pause";
    case LP_FINISH: return "finishing";
    default: return moveKind == MV_GOTO || moveKind == MV_JOG ? "moving" : "idle";
  }
}

void saveSettings() {
  prefs.putFloat("accel", accelRpmS); prefs.putFloat("travel5", travelMm); prefs.putFloat("margin", marginMm);
  prefs.putFloat("lfrom", loopFrom); prefs.putFloat("llen", loopLen); prefs.putFloat("ltime", loopTime);
  prefs.putFloat("lpause", loopPause); prefs.putFloat("lrun", loopRunMin); prefs.putFloat("lrpm", loopRpm);
  prefs.putFloat("light", lightPct); prefs.putUShort("leds", ledCount);
  prefs.putBool("es2", esEnabled); prefs.putBool("eslow", esPressedLow); prefs.putBool("diag", diagEnabled);
  prefs.putBool("inv1", motors[0].invert); prefs.putBool("inv2", motors[1].invert);
}
void loadSettings() {
  accelRpmS = prefs.getFloat("accel", accelRpmS); travelMm = prefs.getFloat("travel5", travelMm)   /* new key: ignores the old 40 mm default */;
  marginMm = prefs.getFloat("margin", marginMm); loopFrom = prefs.getFloat("lfrom", loopFrom);
  loopLen = prefs.getFloat("llen", loopLen); loopTime = prefs.getFloat("ltime", loopTime);
  loopPause = prefs.getFloat("lpause", loopPause); loopRunMin = prefs.getFloat("lrun", loopRunMin);
  loopRpm = prefs.getFloat("lrpm", loopRpm);
  esEnabled = prefs.getBool("es2", esEnabled); esPressedLow = prefs.getBool("eslow", esPressedLow);
  diagEnabled = prefs.getBool("diag", diagEnabled);
  lightPct = prefs.getFloat("light", lightPct); ledCount = prefs.getUShort("leds", ledCount);
  motors[0].invert = prefs.getBool("inv1", motors[0].invert); motors[1].invert = prefs.getBool("inv2", motors[1].invert);
}

bool esRead(uint8_t pin) { return digitalRead(pin) == (esPressedLow ? LOW : HIGH); }

inline void writeDir(Motor &m, int8_t direction) {
  if (direction == 0) direction = 1;
  bool fwd = (direction > 0) != m.invert;
  digitalWrite(m.dirPin, fwd ? HIGH : LOW);
  m.dirState = direction;
}

// Flip a stopped motor's direction and update its DIR pin right away
void setInvert(int i, bool inv) {
  motors[i].invert = inv;
  writeDir(motors[i], motors[i].dirState);   // ISR doesn't touch DIR while stopped
  dirDirty |= (1 << i);
  saveSettings();
  Serial.printf("I Motor %d direction: %s\n", i + 1, inv ? "reversed" : "normal");
}

void ARDUINO_ISR_ATTR onTick() {
  bool justLow[2] = {false, false};
  for (int i = 0; i < 2; i++) {
    if (motors[i].stepHigh) { digitalWrite(motors[i].stepPin, LOW); motors[i].stepHigh = false; justLow[i] = true; }
  }

  if (mode != 0) {
    // One generator (motor 1's) drives both motors
    Motor &g = motors[0];
    int32_t v = g.speed;
    if (v == 0) { g.acc = 0; return; }
    int8_t direction = v > 0 ? 1 : -1;
    if (useTarget && ((direction > 0 && g.position >= isrTarget) || (direction < 0 && g.position <= isrTarget))) { g.acc = 0; return; }
    if (useLimits && ((direction > 0 && g.position >= hiLim) || (direction < 0 && g.position <= loLim))) { g.acc = 0; return; }
    if (esActive && ((direction > 0 && esMaxHit) || (direction < 0 && esMinHit))) { g.acc = 0; return; }
    if (dirDirty || direction != motors[0].dirState || direction != motors[1].dirState) {
      writeDir(motors[0], direction);
      writeDir(motors[1], direction);
      dirDirty = 0;
      return;                                   // wait one tick (DIR setup time)
    }
    g.acc += (uint32_t)(v > 0 ? v : -v);
    if (!justLow[0] && !justLow[1] && g.acc >= TICK_HZ) {
      g.acc -= TICK_HZ;
      digitalWrite(motors[0].stepPin, HIGH);
      digitalWrite(motors[1].stepPin, HIGH);
      motors[0].stepHigh = motors[1].stepHigh = true;
      motors[0].position += direction;
      motors[1].position += direction;
    }
    return;
  }

  // Separate: each motor its own generator
  for (int i = 0; i < 2; i++) {
    Motor &m = motors[i];
    int32_t v = m.speed;
    if (v == 0) { m.acc = 0; continue; }
    int8_t direction = v > 0 ? 1 : -1;
    if (esActive && ((direction > 0 && esMaxHit) || (direction < 0 && esMinHit))) { m.acc = 0; continue; }
    if ((dirDirty & (1 << i)) || direction != m.dirState) { writeDir(m, direction); dirDirty &= ~(1 << i); continue; }
    m.acc += (uint32_t)(v > 0 ? v : -v);
    if (!justLow[i] && m.acc >= TICK_HZ) {
      m.acc -= TICK_HZ;
      digitalWrite(m.stepPin, HIGH);
      m.stepHigh = true;
      m.position += direction;
    }
  }
}

// ---------- Loop maths ----------
// Time to travel 'dist' steps with top speed v and acceleration a (trapezoid or triangle)
float moveTime(float dist, float v, float a) {
  if (v * v / a >= dist) return 2 * sqrtf(dist / a);       // never reaches v
  return dist / v + v / a;
}
// Shortest possible loop time for the current settings
float minLoopTime() {
  float a = rpmToSteps(accelRpmS), d = loopLen * STEPS_PER_MM;
  return 2 * (moveTime(d, rpmToSteps(MAX_RPM), a) + loopPause);
}
// Top speed (steps/s) so that one back-and-forth takes loopTime; 0 if impossible
float loopSpeed() {
  if (loopRpm > 0) return rpmToSteps(min(loopRpm, MAX_RPM));
  float a = rpmToSteps(accelRpmS), d = loopLen * STEPS_PER_MM;
  float t = loopTime / 2 - loopPause;                         // one direction, moving only
  if (d <= 0 || t <= 0 || t * t < 4 * d / a) return 0;        // too short even as a triangle
  float v = a * (t - sqrtf(t * t - 4 * d / a)) / 2;
  return min(v, rpmToSteps(MAX_RPM));
}
// Loop time that results from the current speed
float effLoopTime() {
  float v = loopSpeed();
  if (v <= 0) return 0;
  return 2 * (moveTime(loopLen * STEPS_PER_MM, v, rpmToSteps(accelRpmS)) + loopPause);
}
int32_t loopStartSteps() { return mmToSteps(loopFrom); }
int32_t loopEndSteps()   { return mmToSteps(loopFrom + loopLen); }

// Explain what's wrong with the loop settings, or return true if they're fine
bool checkLoop() {
  float lo = marginMm, hi = travelMm - marginMm;
  if (hi - lo < 1) { Serial.printf("E Travel %.1f mm minus 2 x margin %.1f mm leaves no room. Check 'travel' and 'margin'.\n", travelMm, marginMm); return false; }
  if (loopLen < 0.5f) { Serial.println("E Loop length must be at least 0.5 mm"); return false; }
  if (loopFrom < lo - 0.001f || loopFrom + loopLen > hi + 0.001f) {
    Serial.printf("E Loop %.1f..%.1f mm is outside the safe range %.1f..%.1f mm (travel %.1f, margin %.1f).\n",
                  loopFrom, loopFrom + loopLen, lo, hi, travelMm, marginMm);
    return false;
  }
  if (loopRpm <= 0 && loopSpeed() <= 0) {
    Serial.printf("E Loop time %.1f s is too short for %.1f mm. Minimum is %.1f s with acceleration %.0f rpm/s (raise acceleration or length/time).\n",
                  loopTime, loopLen, minLoopTime(), accelRpmS);
    return false;
  }
  return true;
}

void startMove(MoveKind k, int32_t to, float vmax) {
  moveKind = k; moveTarget = to; moveVmax = vmax;
  isrTarget = to; useTarget = true;
}
void endMoves() { moveKind = MV_NONE; useTarget = false; lp = LP_IDLE; }

// Position profile: brake in time and land exactly on moveTarget. Returns true on arrival.
bool profile(float &want) {
  float a = rpmToSteps(accelRpmS);
  float creep = min(rpmToSteps(5), moveVmax);
  int32_t remaining = moveTarget - motors[0].position;
  if (remaining == 0) { want = 0; return true; }
  float dir = remaining > 0 ? 1 : -1;
  float vstop = sqrtf(2 * a * max(0.0f, fabsf((float)remaining) - 1));
  want = dir * max(creep, min(moveVmax, vstop));
  return false;
}

void loopArrived() {
  uint32_t now = millis();
  bool timeUp = loopRunMin > 0 && now - loopStartMs >= (uint32_t)(loopRunMin * 60000);
  switch (lp) {
    case LP_APPROACH:
      cycleStartMs = now; loopStartMs = now; loopCycles = 0;
      lp = LP_OUT; startMove(MV_LOOP, loopEndSteps(), loopSpeed());
      Serial.println("I Loop started");
      break;
    case LP_OUT:
      if (loopPause > 0) { lp = LP_PAUSE_END; pauseUntil = now + (uint32_t)(loopPause * 1000); }
      else { lp = LP_BACK; startMove(MV_LOOP, loopStartSteps(), loopSpeed()); }
      break;
    case LP_BACK:
      loopCycles++;
      lastCycleS = (now - cycleStartMs) / 1000.0f;
      cycleStartMs = now;                       // next loop starts now (incl. the pause at the start)
      if (timeUp) { endMoves(); Serial.printf("I Loop finished: %lu loops\n", (unsigned long)loopCycles); break; }
      if (loopPause > 0) { lp = LP_PAUSE_START; pauseUntil = now + (uint32_t)(loopPause * 1000); }
      else { lp = LP_OUT; startMove(MV_LOOP, loopEndSteps(), loopSpeed()); }
      break;
    case LP_FINISH:
      endMoves(); Serial.printf("I Loop finished: %lu loops\n", (unsigned long)loopCycles);
      break;
    default: break;
  }
}

void homeFail(const char* why) {
  hs = HS_IDLE; measureAfterHome = false;
  motors[0].target = 0; motors[0].current = 0; motors[0].speed = 0; endMoves();
  Serial.printf("E Homing stopped: %s\n", why);
}

// Homing / measuring: velocity seeks towards a switch, short position moves to back off
void homingStep(float &want) {
  Motor &g = motors[0];
  int32_t maxSeek = mmToSteps(max(travelMm, 20.0f) * 1.5f);   // give up after 1.5 x travel
  const float fast = rpmToSteps(150), slow = rpmToSteps(10);   // 5 mm/s seek: 500 mm in under 2 min
  bool idleMove = (moveKind == MV_NONE);
  switch (hs) {
    case HS_CLEAR:                       // started on the MIN switch: back off first
      if (idleMove) { if (esMinHit) return homeFail("MIN switch still pressed after moving 3 mm away. Check the switch / 'esinvert'."); hs = HS_FAST; seekStart = g.position; }
      break;
    case HS_FAST:
      want = -fast;
      if (esMinHit) { g.current = 0; want = 0; hs = HS_BACK; startMove(MV_JOG, g.position + mmToSteps(2), rpmToSteps(30)); }
      else if (seekStart - g.position > maxSeek) homeFail("MIN switch not found. Check its wiring, or the motor direction ('invert').");
      break;
    case HS_BACK:
      if (idleMove) hs = HS_SLOW;
      break;
    case HS_SLOW:
      want = -slow;
      if (esMinHit) {
        g.current = 0; want = 0;
        motors[0].position = 0; motors[1].position = 0;
        homed = true;
        Serial.println("I Homed: 0 mm = MIN switch");
        if (measureAfterHome) { hs = HS_M_FAST; seekStart = 0; }
        else { hs = HS_PARK; startMove(MV_GOTO, mmToSteps(marginMm), rpmToSteps(150)); }
      }
      break;
    case HS_M_FAST:
      want = fast;
      if (esMaxHit) { g.current = 0; want = 0; hs = HS_M_BACK; startMove(MV_JOG, g.position - mmToSteps(2), rpmToSteps(30)); }
      else if (g.position - seekStart > mmToSteps(1000)) homeFail("MAX switch not found within 1 m.");
      break;
    case HS_M_BACK:
      if (idleMove) hs = HS_M_SLOW;
      break;
    case HS_M_SLOW:
      want = slow;
      if (esMaxHit) {
        g.current = 0; want = 0;
        travelMm = stepsToMm(g.position);
        measureAfterHome = false;
        saveSettings();
        Serial.printf("I Measured travel: %.2f mm (MIN to MAX switch). Saved.\n", travelMm);
        hs = HS_PARK; startMove(MV_GOTO, mmToSteps(marginMm), rpmToSteps(150));
      }
      break;
    case HS_PARK:
      if (idleMove) hs = HS_IDLE;
      break;
    default: break;
  }
}

void ramp(float dt) {
  if (!driversOn) {
    for (auto &m : motors) { m.current = 0; m.target = 0; m.speed = 0; }
    endMoves();
    return;
  }
  if (mode == 0) {
    for (auto &m : motors) {
      float step = rpmToSteps(accelRpmS) * dt;
      if (m.target > m.current + step)      m.current += step;
      else if (m.target < m.current - step) m.current -= step;
      else                                  m.current = m.target;
      m.speed = (int32_t)m.current;
    }
  } else {
    Motor &g = motors[0];
    float want = g.target;
    loLim = mmToSteps(marginMm); hiLim = mmToSteps(travelMm - marginMm);
    useLimits = (mode == 2 && moveKind != MV_JOG && hs == HS_IDLE);
    if (hs != HS_IDLE) homingStep(want);
    // Loop pauses / time limit
    if (lp == LP_PAUSE_END || lp == LP_PAUSE_START) {
      want = 0;
      if ((int32_t)(millis() - pauseUntil) >= 0) {
        if (lp == LP_PAUSE_END) { lp = LP_BACK; startMove(MV_LOOP, loopStartSteps(), loopSpeed()); }
        else { lp = LP_OUT; startMove(MV_LOOP, loopEndSteps(), loopSpeed()); }
      }
    }
    if (lp == LP_OUT && loopRunMin > 0 && millis() - loopStartMs >= (uint32_t)(loopRunMin * 60000)) {
      lp = LP_FINISH; startMove(MV_LOOP, loopStartSteps(), loopSpeed());   // time's up: go back to start, then stop
    }
    if (moveKind != MV_NONE && lp != LP_PAUSE_END && lp != LP_PAUSE_START) {
      if (profile(want)) {
        g.current = 0; g.speed = 0;
        if (moveKind == MV_GOTO || moveKind == MV_JOG) { endMoves(); Serial.printf("I Arrived at %.2f mm\n", stepsToMm(g.position)); }
        else loopArrived();
        want = 0;
      }
    }
    float step = rpmToSteps(accelRpmS) * dt;
    if (want > g.current + step)      g.current += step;
    else if (want < g.current - step) g.current -= step;
    else                              g.current = want;
    g.speed = (int32_t)g.current;
    motors[1].current = g.current;            // mirror for status
    motors[1].target = g.target;
    motors[1].speed = 0;                      // unused in synced/loop mode
  }

  // Apply a pending direction flip once both motors stand still
  for (int i = 0; i < 2; i++)
    if (pendingInv[i] >= 0 && motors[0].current == 0 && motors[1].current == 0) { setInvert(i, pendingInv[i]); pendingInv[i] = -1; }

  // Apply a pending mode switch once both motors stand still
  if (pendingMode >= 0 && motors[0].current == 0 && motors[1].current == 0) {
    for (auto &m : motors) { m.speed = 0; m.acc = 0; m.target = 0; }
    endMoves();
    mode = pendingMode;
    pendingMode = -1;
    dirDirty = 3;
    Serial.printf("I Mode: %s\n", modeName(mode));
    if (mode == 2 && fabsf(stepsToMm(motors[0].position - motors[1].position)) > 0.5f)
      Serial.printf("W Motor positions differ by %.2f mm: loop uses motor 1's position. Level the slider and 'zero' if needed.\n",
                    fabsf(stepsToMm(motors[0].position - motors[1].position)));
  }
}

bool moving() { return motors[0].current != 0 || motors[1].current != 0; }

void emergencyStop() {
  for (auto &m : motors) { m.speed = 0; m.current = 0; m.target = 0; }
  endMoves();
  hs = HS_IDLE; measureAfterHome = false;
}

void setDrivers(bool on) {
  driversOn = on;
  for (auto &m : motors) digitalWrite(m.enPin, on ? LOW : HIGH);   // EN is active low
}

bool needDrivers() {
  if (!driversOn) { setDrivers(true); Serial.println("I Drivers switched ON"); }
  return true;
}

void handle(char* line) {
  char cmd[16] = {0};
  float a[5] = {0, 0, 0, 0, 0};
  int n = sscanf(line, "%15s %f %f %f %f %f", cmd, &a[0], &a[1], &a[2], &a[3], &a[4]);
  if (n < 1) return;
  String c = cmd;
  float a1 = a[0], a2 = a[1];

  if (c == "hb") { lastHb = millis(); hbActive = true; return; }

  if (c == "speed") {
    if (n < 2) { Serial.println("E 'speed' needs a number, e.g. 'speed 6' or 'speed 1 6'"); return; }
    if (mode == 2) { Serial.println("E Loop mode: the speed follows from the loop time. Use 'loop ...' and 'go', or switch mode."); return; }
    if (!driversOn) { Serial.println("E Drivers are OFF: motors cannot move. Turn them on first ('en 1')."); return; }
    if (pendingMode >= 0) { Serial.println("E Still switching mode: wait until both motors have stopped."); return; }
    if (moveKind != MV_NONE) endMoves();      // manual speed cancels a goto
    float rpm = (n >= 3) ? a2 : a1;
    if (fabsf(rpm) > MAX_RPM) Serial.printf("W Speed %.1f rpm is above the limit, using %.0f rpm\n", rpm, rpm > 0 ? MAX_RPM : -MAX_RPM);
  }

  if (c == "speed" && esActive && ((esMinHit && ((n == 2 ? a1 : a2) < 0)) || (esMaxHit && ((n == 2 ? a1 : a2) > 0))))
    Serial.printf("W %s switch is pressed: the motors won't move further that way\n", esMinHit ? "MIN" : "MAX");
  if (c == "speed" && n == 2) {
    float t = rpmToSteps(constrain(a1, -MAX_RPM, MAX_RPM));
    motors[0].target = t;
    motors[1].target = t;
  }
  else if (c == "speed" && n >= 3) {
    if (mode != 0) { Serial.println("E Synced mode: one motor can't get its own speed. Use 'speed <rpm>' or switch with 'mode 0'."); return; }
    int i = (int)a1 - 1;
    if (i < 0 || i > 1) { Serial.printf("E Unknown motor %d: use 1 or 2\n", (int)a1); return; }
    motors[i].target = rpmToSteps(constrain(a2, -MAX_RPM, MAX_RPM));
  }
  else if (c == "mode" || c == "sync") {
    if (n < 2 || a1 < 0 || a1 > (c == "sync" ? 1 : 2)) { Serial.println("E 'mode' needs 0 (separate), 1 (synced) or 2 (loop)"); return; }
    int8_t want = (int8_t)a1;
    if (want == mode && pendingMode < 0) { Serial.println("OK"); return; }
    for (auto &m : motors) m.target = 0;     // ramp down, then switch (see ramp())
    endMoves();
    pendingMode = want;
  }
  else if (c == "loop") {
    if (n < 4) { Serial.println("E 'loop' needs: from_mm length_mm loop_s [pause_s] [run_min], e.g. 'loop 5 30 40 0 0'"); return; }
    float of = loopFrom, ol = loopLen, ot = loopTime, op = loopPause, orun = loopRunMin;
    loopFrom = a[0]; loopLen = a[1]; loopTime = a[2];
    if (n >= 5) loopPause = max(0.0f, a[3]);
    if (n >= 6) loopRunMin = max(0.0f, a[4]);
    if (!checkLoop()) { loopFrom = of; loopLen = ol; loopTime = ot; loopPause = op; loopRunMin = orun; return; }
    saveSettings();
    float v = loopSpeed();
    Serial.printf("I Loop %.1f..%.1f mm, %.1f s per loop, pause %.1f s, run %s: top speed %.1f rpm (%.2f mm/s)\n",
                  loopFrom, loopFrom + loopLen, loopTime, loopPause, loopRunMin > 0 ? String(String(loopRunMin, 1) + " min").c_str() : "until stopped",
                  v * 60 / STEPS_PER_REV, v / STEPS_PER_MM);
    // Running? New speed/ends apply from the next leg
    if (lp == LP_OUT) startMove(MV_LOOP, loopEndSteps(), v);
    else if (lp == LP_BACK || lp == LP_APPROACH || lp == LP_FINISH) startMove(MV_LOOP, loopStartSteps(), v);
  }
  else if (c == "endstops" || c == "esinvert" || c == "diag") {
    if (n < 2) { Serial.printf("E '%s' needs 0 or 1\n", cmd); return; }
    if (c == "endstops") { esEnabled = a1 != 0; if (!esEnabled) homed = false; }
    else if (c == "esinvert") esPressedLow = a1 != 0;
    else diagEnabled = a1 != 0;
    saveSettings();
    if (c == "endstops") Serial.println(esEnabled ? "I End stops ON: press each switch and check the page shows it" : "I End stops OFF");
  }
  else if (c == "light") {
    if (n < 2) { Serial.println("E 'light' needs a brightness 0..100 %"); return; }
    lightPct = constrain(a1, 0.0f, 100.0f);
    saveSettings(); showLight();
  }
  else if (c == "leds") {
    if (n < 2 || a1 < 1 || a1 > 300) { Serial.println("E 'leds' needs the number of LEDs, 1..300"); return; }
    ledCount = (uint16_t)a1;
    saveSettings(); showLight();
  }
  else if (c == "home" || c == "measure") {
    if (!esEnabled) { Serial.println("E End stops are off. Turn them on first ('endstops 1')."); return; }
    if (mode == 0) { Serial.println("E Homing needs synced or loop mode, so both motors move together."); return; }
    if (lp != LP_IDLE || moving()) { Serial.println("E Stop the motors first"); return; }
    needDrivers();
    endMoves(); motors[0].target = 0;
    measureAfterHome = (c == "measure");
    if (esMinHit) { hs = HS_CLEAR; startMove(MV_JOG, motors[0].position + mmToSteps(3), rpmToSteps(30)); }
    else { hs = HS_FAST; seekStart = motors[0].position; }
    Serial.println(measureAfterHome ? "I Measuring: homing to MIN, then moving to MAX" : "I Homing: moving to the MIN switch");
  }
  else if (c == "loopspeed") {
    if (n < 2 || a1 < 0) { Serial.println("E 'loopspeed' needs rpm (0 = use the loop time)"); return; }
    if (a1 > MAX_RPM) Serial.printf("W Limited to %.0f rpm\n", MAX_RPM);
    loopRpm = min(a1, MAX_RPM);
    saveSettings();
    if (moveKind == MV_LOOP) moveVmax = loopSpeed();      // applies right away
  }
  else if (c == "go") {
    if (mode != 2) { Serial.println("E 'go' only works in loop mode ('mode 2')"); return; }
    if (esEnabled && !homed) { Serial.println("E Home first (button 'Home' or 'home'), so 0 mm is at the MIN switch."); return; }
    if (hs != HS_IDLE) { Serial.println("E Still homing: wait until it's done."); return; }
    if (pendingMode >= 0) { Serial.println("E Still switching mode: wait until stopped."); return; }
    if (!checkLoop()) return;
    needDrivers();
    lp = LP_APPROACH;
    int32_t p = motors[0].position, s = loopStartSteps();
    if (p == s) { loopArrived(); }
    else {
      Serial.printf("I Moving to the loop start (%.1f mm) first\n", loopFrom);
      startMove(MV_LOOP, s, loopSpeed());
    }
  }
  else if (c == "goto") {
    if (n < 2) { Serial.println("E 'goto' needs a position in mm"); return; }
    if (mode == 0) { Serial.println("E 'goto' needs synced or loop mode"); return; }
    if (lp != LP_IDLE) { Serial.println("E Stop the loop first"); return; }
    float lo = marginMm, hi = travelMm - marginMm, t = constrain(a1, lo, hi);
    if (t != a1) Serial.printf("W %.2f mm is outside the safe range %.1f..%.1f mm: going to %.2f mm\n", a1, lo, hi, t);
    needDrivers();
    motors[0].target = 0;
    startMove(MV_GOTO, mmToSteps(t), rpmToSteps(150));
  }
  else if (c == "jog") {
    if (n < 2) { Serial.println("E 'jog' needs a distance in mm, e.g. 'jog -1'"); return; }
    if (mode == 0) { Serial.println("E 'jog' needs synced or loop mode"); return; }
    if (lp != LP_IDLE) { Serial.println("E Stop the loop first"); return; }
    needDrivers();
    motors[0].target = 0;
    startMove(MV_JOG, motors[0].position + mmToSteps(a1), rpmToSteps(150));
  }
  else if (c == "stop") {
    for (auto &m : motors) m.target = 0;
    if (hs != HS_IDLE) { hs = HS_IDLE; measureAfterHome = false; Serial.println("W Homing cancelled"); }
    if (moveKind != MV_NONE) { endMoves(); }
  }
  else if (c == "estop")  emergencyStop();
  else if (c == "en") {
    if (n < 2) { Serial.println("E 'en' needs 0 (off) or 1 (on)"); return; }
    setDrivers(a1 != 0);
    Serial.println(driversOn ? "I Drivers ON (EN pins low)" : "I Drivers OFF (EN pins high): motors are free");
  }
  else if (c == "accel") {
    if (n < 2 || a1 <= 0) { Serial.println("E 'accel' needs a positive number in rpm/s"); return; }
    if (a1 < 1 || a1 > 5000) Serial.println("W Acceleration limited to 1..5000 rpm/s");
    accelRpmS = constrain(a1, 1.0f, 5000.0f);
    saveSettings();
  }
  else if (c == "travel" || c == "margin") {
    if (n < 2 || a1 < 0) { Serial.printf("E '%s' needs a number in mm\n", cmd); return; }
    if (lp != LP_IDLE) { Serial.println("E Stop the loop first"); return; }
    if (c == "travel") travelMm = a1; else marginMm = a1;
    saveSettings();
    Serial.printf("I Safe range now %.1f..%.1f mm\n", marginMm, travelMm - marginMm);
  }
  else if (c == "zero") {
    if (moving()) { Serial.println("E Stop the motors first, then 'zero'"); return; }
    motors[0].position = 0; motors[1].position = 0;   // 32-bit writes are atomic
    homed = false;
    Serial.println("I Position set to 0 mm");
  }
  else if (c == "invert") {
    int i = (int)a1 - 1;
    if (i < 0 || i > 1) { Serial.printf("E Unknown motor %d: use 1 or 2\n", (int)a1); return; }
    if (n < 3) { Serial.println("E 'invert' needs a motor and 0/1, e.g. 'invert 2 1'"); return; }
    if (moving()) {
      // Never flip a running motor: ramp both down, flip once stopped (see applyPendingInvert)
      pendingInv[i] = (a2 != 0);
      for (auto &m : motors) m.target = 0;
      if (hs != HS_IDLE) { hs = HS_IDLE; measureAfterHome = false; Serial.println("W Homing cancelled"); }
      endMoves();
      Serial.printf("I Motor %d: stopping, then reversing\n", i + 1);
    } else {
      pendingInv[i] = -1;
      setInvert(i, a2 != 0);
    }
  }
  else { Serial.printf("E Unknown command '%s'. Valid: mode, speed, loop, go, stop, estop, goto, jog, zero, travel, margin, en, accel, invert, endstops, esinvert, home, measure, diag, light, leds\n", cmd); return; }
  Serial.println("OK");
}

// ---------- TMC2209 UART (read only) ----------
uint8_t tmcCrc(const uint8_t* d, int len) {
  uint8_t crc = 0;
  for (int i = 0; i < len; i++) {
    uint8_t b = d[i];
    for (int j = 0; j < 8; j++) {
      if ((crc >> 7) ^ (b & 1)) crc = (crc << 1) ^ 0x07; else crc <<= 1;
      b >>= 1;
    }
  }
  return crc;
}
// Read one register from driver k. Returns false if it didn't answer.
bool tmcRead(int k, uint8_t reg, uint32_t &val) {
  static int curPins = -1;
  if (curPins != k) { Serial1.setPins(DRV_RX[k], DRV_TX[k]); curPins = k; delay(1); }
  while (Serial1.available()) Serial1.read();
  uint8_t req[4] = {0x05, 0x00, reg, 0};
  req[3] = tmcCrc(req, 3);
  Serial1.write(req, 4);
  Serial1.flush();
  // RX is wired to the same line, so we first get our own 4 bytes back (echo), then 8 reply bytes
  uint8_t buf[12]; int got = 0;
  uint32_t t0 = micros();
  while (got < 12 && micros() - t0 < 6000) { if (Serial1.available()) buf[got++] = Serial1.read(); }
  // Find the reply (starts with 0x05 0xFF reg)
  for (int i = 0; i + 8 <= got; i++) {
    if (buf[i] == 0x05 && buf[i + 1] == 0xFF && buf[i + 2] == reg && tmcCrc(buf + i, 7) == buf[i + 7]) {
      val = ((uint32_t)buf[i + 3] << 24) | ((uint32_t)buf[i + 4] << 16) | ((uint32_t)buf[i + 5] << 8) | buf[i + 6];
      return true;
    }
  }
  return false;
}
void pollDrivers() {
  static uint32_t last = 0; static int k = 0;
  if (!diagEnabled || millis() - last < 250) return;
  last = millis();
  if (DRV_TX[k] == NO_PIN) { diag[k].answered = false; k ^= 1; return; }   // no UART wire for this driver
  uint32_t ds, gs;
  bool ok = tmcRead(k, 0x6F, ds) && tmcRead(k, 0x01, gs);
  bool was = diag[k].answered;
  diag[k].answered = ok;
  if (ok) {
    diag[k].drvStatus = ds; diag[k].gstat = gs; diag[k].lastOk = millis();
    if (!was) Serial.printf("I Driver %d answers over UART\n", k + 1);
  } else if (was) {
    Serial.printf("E Driver %d stopped answering: motor power (VIN) lost, or the UA wire came loose\n", k + 1);
  }
  k ^= 1;
}

void setup() {
  Serial.begin(115200);
  prefs.begin("flower", false);
  loadSettings();
  pinMode(ES_MIN_PIN, INPUT_PULLUP);
  pinMode(ES_MAX_PIN, INPUT_PULLUP);
  Serial1.begin(115200, SERIAL_8N1, DRV_RX[0], DRV_TX[0]);
  strip.begin();
  showLight();                     // solid white right away
  for (auto &m : motors) {
    pinMode(m.stepPin, OUTPUT);
    pinMode(m.dirPin, OUTPUT);
    pinMode(m.enPin, OUTPUT);
    digitalWrite(m.stepPin, LOW);
  }
  setDrivers(true);

  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTick);
  timerAlarm(timer, 1000000 / TICK_HZ, true, 0);

  // Report why the board (re)started: a brown-out means the power dipped
  esp_reset_reason_t r = esp_reset_reason();
  const char* why =
    r == ESP_RST_POWERON  ? "power on" :
    r == ESP_RST_SW       ? "software reset" :
    r == ESP_RST_PANIC    ? "CRASH (panic)" :
    r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT ? "CRASH (watchdog)" :
    r == ESP_RST_BROWNOUT ? "BROWN-OUT (supply voltage dipped)" :
    r == ESP_RST_USB      ? "USB (port opened)" :
    r == ESP_RST_EXT      ? "reset button" : "other";
  Serial.printf("I Stepper control ready (mode: SYNCED), start-up reason: %s\n", why);
  Serial.println("I Position is 0 mm now: the slider is assumed to be at the start of the screw.");
  if (r == ESP_RST_BROWNOUT) Serial.println("E The board restarted because its power dipped. Check the USB cable/port and that motor power is not shared with the ESP32.");
  if (r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT) Serial.println("E The board restarted after a crash. Tell Claude what you did just before.");
}

void loop() {
  static char buf[96];
  static uint8_t len = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (len) { buf[len] = 0; handle(buf); len = 0; }
    } else if (len < sizeof(buf) - 1) {
      buf[len++] = ch;
    }
  }

  static uint32_t prev = micros();
  uint32_t now = micros();
  if (now - prev >= 5000) {
    float dt = (now - prev) / 1e6f;
    prev = now;
    ramp(dt);
  }

  // End stops: read, block in the ISR, and stop + report if one is hit while moving
  {
    bool mn = esRead(ES_MIN_PIN), mx = esRead(ES_MAX_PIN);
    esMinHit = mn; esMaxHit = mx;
    esActive = esEnabled;
    static bool reported = false;
    if (esEnabled && hs == HS_IDLE) {
      float v0 = motors[0].current, v1 = motors[1].current;
      bool into = (mn && (v0 < 0 || v1 < 0)) || (mx && (v0 > 0 || v1 > 0));
      if (into && !reported) {
        emergencyStop();
        Serial.printf("E %s end stop hit at %.2f mm: motors stopped. Move away from it in the other direction.\n",
                      mn ? "MIN" : "MAX", stepsToMm(motors[0].position));
        reported = true;
      }
      if (!mn && !mx) reported = false;
    }
  }
  pollDrivers();

  // Safety net: control page gone -> stop immediately
  if (hbActive && millis() - lastHb > 1500) {
    hbActive = false;
    if (moving() || lp != LP_IDLE) {
      emergencyStop();
      Serial.println("E Lost contact with the control page (no heartbeat for 1.5 s): motors stopped.");
    }
  }

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= 100) {
    lastStatus = millis();
    float left = (lp != LP_IDLE && loopRunMin > 0) ? max(0.0f, loopRunMin * 60 - (millis() - loopStartMs) / 1000.0f) : -1;
    Serial.printf("S {\"up\":%lu,\"on\":%s,\"accel\":%.0f,\"mode\":%d,\"sync\":%s,\"switching\":%s,"
                  "\"m\":[{\"rpm\":%.1f,\"revs\":%.3f,\"inv\":%d},{\"rpm\":%.1f,\"revs\":%.3f,\"inv\":%d}],"
                  "\"travel\":%.1f,\"margin\":%.1f,"
                  "\"loop\":{\"phase\":\"%s\",\"from\":%.1f,\"len\":%.1f,\"time\":%.1f,\"pause\":%.1f,\"run\":%.1f,"
                  "\"rpm\":%.1f,\"n\":%lu,\"last\":%.1f,\"left\":%.0f,\"min\":%.1f,\"lrpm\":%.1f,\"eff\":%.1f},",
      (unsigned long)(millis() / 1000), driversOn ? "true" : "false", accelRpmS,
      (int)mode, mode != 0 ? "true" : "false", pendingMode >= 0 ? "true" : "false",
      motors[0].current * 60.0f / STEPS_PER_REV, motors[0].position / STEPS_PER_REV, (int)(pendingInv[0] >= 0 ? pendingInv[0] : motors[0].invert),
      motors[1].current * 60.0f / STEPS_PER_REV, motors[1].position / STEPS_PER_REV, (int)(pendingInv[1] >= 0 ? pendingInv[1] : motors[1].invert),
      travelMm, marginMm,
      phaseName(), loopFrom, loopLen, loopTime, loopPause, loopRunMin,
      loopSpeed() * 60 / STEPS_PER_REV, (unsigned long)loopCycles, lastCycleS, left, minLoopTime(), loopRpm, effLoopTime());
    Serial.printf("\"es\":{\"on\":%s,\"low\":%s,\"min\":%d,\"max\":%d,\"homed\":%s,\"home\":\"%s\"},",
      esEnabled ? "true" : "false", esPressedLow ? "true" : "false", (int)esMinHit, (int)esMaxHit, homed ? "true" : "false", homeName());
    Serial.printf("\"light\":{\"pct\":%.0f,\"n\":%u},", lightPct, (unsigned)ledCount);
    Serial.printf("\"diag\":%s,\"drv\":[", diagEnabled ? "true" : "false");
    for (int k = 0; k < 2; k++) {
      uint32_t d = diag[k].drvStatus, g = diag[k].gstat;
      Serial.printf("%s{\"ok\":%d,\"otpw\":%d,\"ot\":%d,\"s2g\":%d,\"s2vs\":%d,\"ol\":%d,\"uv\":%d,\"cs\":%d,\"stst\":%d}",
        k ? "," : "", (int)diag[k].answered, (int)(d & 1), (int)((d >> 1) & 1), (int)((d >> 2) & 3 ? 1 : 0), (int)((d >> 4) & 3 ? 1 : 0),
        (int)((d >> 6) & 3 ? 1 : 0), (int)((g >> 2) & 1), (int)((d >> 16) & 31), (int)((d >> 31) & 1));
    }
    Serial.println("]}");
  }
}
