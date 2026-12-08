// Stepper sweep test – both motors move ONE slider back and forth along the lead screws
// ESP32-C6 + 2x TMC2225 (1/8 microstepping), USB 115200 baud
// Same wiring as steppertest_usb / steppertest_sync:
//   motor 1: STEP 4,  DIR 5,  EN 6
//   motor 2: STEP 18, DIR 19, EN 20
// Arduino IDE: Tools -> USB CDC On Boot = Enabled.
//
// The two motors are always synced: one step generator pulses both STEP pins in the
// same timer tick, so the slider never skews.
//
// !!! THERE ARE NO END STOPS. The sketch assumes the slider is at the START of the
// !!! screw (0 mm) when the board starts or when you send 'zero'.
// !!! Before the first run: move the slider to the start by hand (drivers off) or with
// !!! 'jog', then send 'zero'. Then 'start'.
//
// It sweeps between  MARGIN_MM  and  TRAVEL_MM - MARGIN_MM  and never steps outside
// that range (checked in the step interrupt itself).
//
// Commands (Serial Monitor, line ending "Newline"):
//   start                  start sweeping back and forth
//   stop                   finish smoothly at the current spot (ramps down)
//   estop                  stop immediately
//   speed <rpm>            sweep speed (default 60 rpm = 2 mm/s)
//   accel <rpm/s>          ramp up/down rate
//   travel <mm>            usable screw travel, 0 mm = start of the screw
//   margin <mm>            leeway kept free at each end
//   goto <mm>              move to one position and stop there (within the margins)
//   jog <mm>               move by this distance, IGNORING the margins (to find the start)
//   zero                   "the slider is at the start of the screw now" (position = 0 mm)
//   en <0|1>               drivers off/on
//   invert <1|2> <0|1>     flip one motor's direction (only while stopped)
//   hb                     heartbeat from a control page (optional; once sent, missing 1.5 s -> estop)
// Replies: OK, E <error>, W <warning>, I <info>. Status every 100 ms: S {json}

#include "esp_system.h"

// ---------- SET THESE FOR YOUR BUILD ----------
float TRAVEL_MM = 40.0;        // usable length of the screw the slider can travel (MEASURE THIS)
float MARGIN_MM = 5.0;         // leeway at each end
float sweepRpm  = 60;          // sweep speed
float accelRpmS = 30;          // ramp
// ----------------------------------------------

const float STEPS_PER_REV = 1600;   // 200 x 8 microsteps
const float MM_PER_REV    = 2.0;    // TR8x2 lead screw
const float STEPS_PER_MM  = STEPS_PER_REV / MM_PER_REV;   // 800
const float MAX_RPM = 600;
const uint32_t TICK_HZ = 40000;

struct Motor { uint8_t stepPin, dirPin, enPin; bool invert; };
Motor motors[2] = {
  {4, 5, 6, false},       // motor 1: STEP, DIR, EN
  {18, 19, 20, false},    // motor 2: STEP, DIR, EN
};

// Shared with the interrupt
volatile int32_t speedSteps = 0;     // signed steps/s
volatile int32_t position = 0;       // steps, 0 = start of the screw
volatile int32_t lowLimit = 0;       // ISR never steps below / above these
volatile int32_t highLimit = 0;
volatile bool dirDirty = true;
volatile int32_t isrTarget = 0;     // ISR stops exactly here when useTarget
volatile bool useTarget = false;
uint32_t acc = 0;
bool stepHigh = false;
int8_t dirState = 0;

enum State { IDLE, SWEEP, GOTO, STOPPING };
void setDrivers(bool on);
State state = IDLE;
int32_t target = 0;                  // steps
float current = 0;                   // steps/s (signed), ramped
uint32_t cycles = 0;                 // completed back-and-forth sweeps
bool driversOn = true;
hw_timer_t* timer = nullptr;
uint32_t lastHb = 0;
bool hbActive = false;

int32_t mmToSteps(float mm) { return (int32_t)lroundf(mm * STEPS_PER_MM); }
float stepsToMm(int32_t s) { return s / STEPS_PER_MM; }
float rpmToSteps(float rpm) { return rpm * STEPS_PER_REV / 60.0f; }
int32_t sweepLow()  { return mmToSteps(MARGIN_MM); }
int32_t sweepHigh() { return mmToSteps(TRAVEL_MM - MARGIN_MM); }
const char* stateName() { return state == SWEEP ? "sweeping" : state == GOTO ? "moving" : state == STOPPING ? "stopping" : "idle"; }

void ARDUINO_ISR_ATTR onTick() {
  bool justLow = false;
  if (stepHigh) {
    digitalWrite(motors[0].stepPin, LOW);
    digitalWrite(motors[1].stepPin, LOW);
    stepHigh = false; justLow = true;
  }
  int32_t v = speedSteps;
  if (v == 0) { acc = 0; return; }
  int8_t direction = v > 0 ? 1 : -1;
  // Hard limit: never step past the allowed range
  if ((direction > 0 && position >= highLimit) || (direction < 0 && position <= lowLimit)) { acc = 0; return; }
  if (useTarget && ((direction > 0 && position >= isrTarget) || (direction < 0 && position <= isrTarget))) { acc = 0; return; }
  if (direction != dirState || dirDirty) {
    for (auto &m : motors) digitalWrite(m.dirPin, ((direction > 0) != m.invert) ? HIGH : LOW);
    dirState = direction; dirDirty = false;
    return;                                   // DIR setup time: wait one tick
  }
  acc += (uint32_t)(v > 0 ? v : -v);
  if (!justLow && acc >= TICK_HZ) {
    acc -= TICK_HZ;
    digitalWrite(motors[0].stepPin, HIGH);
    digitalWrite(motors[1].stepPin, HIGH);
    stepHigh = true;
    position += direction;
  }
}

void estop() { current = 0; speedSteps = 0; state = IDLE; useTarget = false; }

bool checkRange(const char* what) {
  if (TRAVEL_MM <= 2 * MARGIN_MM + 1) {
    Serial.printf("E %s: travel %.1f mm minus 2 x margin %.1f mm leaves no room to move\n", what, TRAVEL_MM, MARGIN_MM);
    return false;
  }
  return true;
}

// Start a move to 'to' (steps) inside the given limits
void moveTo(int32_t to, int32_t lo, int32_t hi, State s) {
  target = constrain(to, lo, hi);
  lowLimit = lo; highLimit = hi;
  isrTarget = target; useTarget = true;
  state = s;
}

// Called every 5 ms: speed profile that brakes in time and lands exactly on 'target'
void control(float dt) {
  if (!driversOn) { estop(); return; }
  float a = rpmToSteps(accelRpmS);
  float vmax = rpmToSteps(sweepRpm);
  float creep = min(rpmToSteps(5), vmax);       // slow final approach
  float want = 0;
  int32_t pos = position;

  if (state == SWEEP || state == GOTO) {
    int32_t remaining = target - pos;
    if (remaining == 0) {
      // Arrived (the ISR never steps past the target)
      current = 0; speedSteps = 0;
      if (state == SWEEP) {
        if (target == sweepHigh()) target = sweepLow();
        else { target = sweepHigh(); cycles++; }
        isrTarget = target;
      } else {
        state = IDLE; useTarget = false;
        Serial.printf("I Arrived at %.2f mm\n", stepsToMm(pos));
      }
      return;
    }
    float dir = remaining > 0 ? 1 : -1;
    float dist = fabsf((float)remaining);
    // Highest speed from which we can still stop within 'dist'
    float vstop = sqrtf(2 * a * max(0.0f, dist - 1));
    want = dir * max(creep, min(vmax, vstop));
  } else if (state == STOPPING) {
    useTarget = false;
    want = 0;
    if (current == 0) { state = IDLE; Serial.printf("I Stopped at %.2f mm\n", stepsToMm(pos)); }
  }

  float step = a * dt;
  if (want > current + step) current += step;
  else if (want < current - step) current -= step;
  else current = want;
  speedSteps = (int32_t)current;
}

void handle(char* line) {
  char cmd[16] = {0};
  float a1 = 0, a2 = 0;
  int n = sscanf(line, "%15s %f %f", cmd, &a1, &a2);
  if (n < 1) return;
  String c = cmd;

  if (c == "hb") { lastHb = millis(); hbActive = true; return; }

  if (c == "start") {
    if (!driversOn) { setDrivers(true); Serial.println("I Drivers switched ON"); }
    if (!checkRange("Cannot start")) return;
    int32_t lo = sweepLow(), hi = sweepHigh(), p = position;
    if (p < lo - mmToSteps(0.5) || p > hi + mmToSteps(0.5))
      Serial.printf("W Slider is at %.2f mm, outside the sweep range %.1f..%.1f mm: moving into range first\n", stepsToMm(p), MARGIN_MM, TRAVEL_MM - MARGIN_MM);
    // Go to the nearer end first, but allow the path from outside the range
    int32_t first = (abs(p - lo) <= abs(p - hi)) ? lo : hi;
    moveTo(first, min(lo, p), max(hi, p), SWEEP);
    // Once inside, tighten the limits (done in loop)
    Serial.printf("I Sweeping %.1f .. %.1f mm at %.0f rpm (%.2f mm/s)\n", MARGIN_MM, TRAVEL_MM - MARGIN_MM, sweepRpm, sweepRpm / 60 * MM_PER_REV);
  }
  else if (c == "stop")   { if (state != IDLE) state = STOPPING; }
  else if (c == "estop")  estop();
  else if (c == "speed") {
    if (n < 2 || a1 <= 0) { Serial.println("E 'speed' needs a positive rpm, e.g. 'speed 60'"); return; }
    if (a1 > MAX_RPM) Serial.printf("W Limited to %.0f rpm\n", MAX_RPM);
    sweepRpm = constrain(a1, 1.0f, MAX_RPM);
  }
  else if (c == "accel") {
    if (n < 2 || a1 <= 0) { Serial.println("E 'accel' needs a positive number in rpm/s"); return; }
    accelRpmS = constrain(a1, 1.0f, 5000.0f);
  }
  else if (c == "travel" || c == "margin") {
    if (state != IDLE) { Serial.println("E Stop first ('stop'), then change travel/margin"); return; }
    if (n < 2 || a1 < 0) { Serial.printf("E '%s' needs a number in mm\n", cmd); return; }
    if (c == "travel") TRAVEL_MM = a1; else MARGIN_MM = a1;
    if (!checkRange("Check the numbers")) return;
    Serial.printf("I Sweep range now %.1f .. %.1f mm\n", MARGIN_MM, TRAVEL_MM - MARGIN_MM);
  }
  else if (c == "goto") {
    if (n < 2) { Serial.println("E 'goto' needs a position in mm"); return; }
    if (!checkRange("Cannot move")) return;
    if (a1 < MARGIN_MM || a1 > TRAVEL_MM - MARGIN_MM)
      Serial.printf("W %.2f mm is outside %.1f..%.1f mm: going to the nearest allowed spot\n", a1, MARGIN_MM, TRAVEL_MM - MARGIN_MM);
    if (!driversOn) setDrivers(true);
    int32_t p = position;
    moveTo(constrain(mmToSteps(a1), sweepLow(), sweepHigh()), min(sweepLow(), p), max(sweepHigh(), p), GOTO);
  }
  else if (c == "jog") {
    if (n < 2) { Serial.println("E 'jog' needs a distance in mm, e.g. 'jog -5'"); return; }
    if (state != IDLE) { Serial.println("E Stop first"); return; }
    if (!driversOn) setDrivers(true);
    int32_t p = position, t = p + mmToSteps(a1);
    Serial.println("W Jog ignores the margins: watch the slider");
    moveTo(t, min(p, t), max(p, t), GOTO);
  }
  else if (c == "zero") {
    if (state != IDLE) { Serial.println("E Stop first, then 'zero'"); return; }
    position = 0;
    Serial.println("I Position set to 0 mm (start of the screw)");
  }
  else if (c == "en") {
    if (n < 2) { Serial.println("E 'en' needs 0 or 1"); return; }
    setDrivers(a1 != 0);
    Serial.println(driversOn ? "I Drivers ON" : "I Drivers OFF: slider can be moved by hand (then 'zero' at the start)");
  }
  else if (c == "invert") {
    int i = (int)a1 - 1;
    if (n < 3 || i < 0 || i > 1) { Serial.println("E Use 'invert <1|2> <0|1>'"); return; }
    if (state != IDLE) { Serial.println("E Stop first"); return; }
    motors[i].invert = (a2 != 0);
    dirDirty = true;
  }
  else { Serial.printf("E Unknown command '%s'. Valid: start, stop, estop, speed, accel, travel, margin, goto, jog, zero, en, invert\n", cmd); return; }
  Serial.println("OK");
}

void setDrivers(bool on) {
  driversOn = on;
  for (auto &m : motors) digitalWrite(m.enPin, on ? LOW : HIGH);   // EN is active low
  if (!on) estop();
}

void setup() {
  Serial.begin(115200);
  for (auto &m : motors) {
    pinMode(m.stepPin, OUTPUT); pinMode(m.dirPin, OUTPUT); pinMode(m.enPin, OUTPUT);
    digitalWrite(m.stepPin, LOW);
  }
  setDrivers(true);

  timer = timerBegin(1000000);
  timerAttachInterrupt(timer, &onTick);
  timerAlarm(timer, 1000000 / TICK_HZ, true, 0);

  delay(300);
  Serial.printf("I Sweep test ready. Assuming the slider is at 0 mm (start of the screw).\n");
  Serial.printf("I Sweep range %.1f .. %.1f mm (travel %.1f, margin %.1f). Send 'start' to begin.\n",
                MARGIN_MM, TRAVEL_MM - MARGIN_MM, TRAVEL_MM, MARGIN_MM);
  if (esp_reset_reason() == ESP_RST_BROWNOUT)
    Serial.println("E The board restarted because its power dipped. The slider position is no longer known: move it to the start and send 'zero'.");
}

void loop() {
  static char buf[64];
  static uint8_t len = 0;
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') { if (len) { buf[len] = 0; handle(buf); len = 0; } }
    else if (len < sizeof(buf) - 1) buf[len++] = ch;
  }

  static uint32_t prev = micros();
  uint32_t now = micros();
  if (now - prev >= 5000) {
    float dt = (now - prev) / 1e6f;
    prev = now;
    control(dt);
    // While sweeping, once the slider is inside the range, lock the limits to the range
    if (state == SWEEP) {
      int32_t p = position, lo = sweepLow(), hi = sweepHigh();
      if (p >= lo && p <= hi) { lowLimit = lo; highLimit = hi; }
    }
  }

  if (hbActive && millis() - lastHb > 1500) {
    hbActive = false;
    if (state != IDLE) { estop(); Serial.println("E Lost contact with the control page: motors stopped."); }
  }

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= 100) {
    lastStatus = millis();
    Serial.printf("S {\"up\":%lu,\"on\":%s,\"state\":\"%s\",\"pos\":%.2f,\"target\":%.2f,\"rpm\":%.1f,"
                  "\"min\":%.1f,\"max\":%.1f,\"travel\":%.1f,\"cycles\":%lu}\n",
      (unsigned long)(millis() / 1000), driversOn ? "true" : "false", stateName(),
      stepsToMm(position), stepsToMm(target), current * 60.0f / STEPS_PER_REV,
      MARGIN_MM, TRAVEL_MM - MARGIN_MM, TRAVEL_MM, (unsigned long)cycles);
  }
}
