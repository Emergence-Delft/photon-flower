// Stepper test – 2 motors, SYNCED or SEPARATE control via USB (115200 baud)
// ESP32-C6 + 2x TMC2225 (1/8 microstepping)
// Same wiring as the original steppertest_usb:
//   motor 1: STEP 4,  DIR 5,  EN 6
//   motor 2: STEP 18, DIR 19, EN 20
// Arduino IDE: Tools -> USB CDC On Boot = Enabled (otherwise Serial is silent on the USB port).
// Control: open "steppertest_control.html" in Chrome or Edge and click "Connect",
// or type the commands below in the Serial Monitor (line ending "Newline").
// Close the Serial Monitor before using the page, otherwise the port is busy.
//
// Modes:
//   SYNCED   – one speed, one ramp, one step generator. Every step pulses both
//              STEP pins in the same timer tick, so both motors make exactly the
//              same steps at the same moment.
//   SEPARATE – each motor has its own speed and ramp (like the original sketch).
// Switching mode first ramps both motors to 0; the new mode starts once both are stopped.
//
// Commands (one per line):
//   sync <0|1>           0 = separate, 1 = synced
//   speed <rpm>          speed for both motors (any mode); negative = reverse, 0 = stop
//   speed <1|2> <rpm>    speed for one motor (separate mode only)
//   stop                 stop both motors smoothly
//   estop                stop both motors immediately
//   en <0|1>             drivers off/on
//   accel <rpm/s>        how fast the motors ramp up and down
//   invert <1|2> <0|1>   flip one motor's direction (motors must be stopped)
//   zero                 reset both position counters
//   hb                   heartbeat from the control page; missing for 1.5 s -> emergency stop
// Replies: OK = done, E <text> = error (command refused / problem), W <text> = warning,
//          I <text> = information. Every 100 ms the ESP32 sends a status line: S {json}

#include "esp_system.h"

const float STEPS_PER_REV = 1600;   // 200 x 8 microsteps
const float MAX_RPM = 600;
const uint32_t TICK_HZ = 40000;
float accelRpmS = 30;     // rpm per second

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
  {18, 19, 20, false},    // motor 2: STEP, DIR, EN
};

volatile bool synced = true;      // current mode
int8_t pendingMode = -1;          // -1 = none, 0 = separate, 1 = synced (applied once stopped)
volatile bool dirDirty = true;    // re-write DIR pins (after invert change)

bool driversOn = true;
hw_timer_t* timer = nullptr;
uint32_t lastHb = 0;
bool hbActive = false;

float rpmToSteps(float rpm) { return rpm * STEPS_PER_REV / 60.0f; }

inline void writeDir(Motor &m, int8_t direction) {
  bool fwd = (direction > 0) != m.invert;
  digitalWrite(m.dirPin, fwd ? HIGH : LOW);
  m.dirState = direction;
}

void ARDUINO_ISR_ATTR onTick() {
  bool justLow[2] = {false, false};
  for (int i = 0; i < 2; i++) {
    if (motors[i].stepHigh) { digitalWrite(motors[i].stepPin, LOW); motors[i].stepHigh = false; justLow[i] = true; }
  }
  bool forceDir = dirDirty;
  dirDirty = false;

  if (synced) {
    // One generator (motor 1's) drives both motors
    Motor &g = motors[0];
    int32_t v = g.speed;
    if (v == 0) { g.acc = 0; return; }
    int8_t direction = v > 0 ? 1 : -1;
    if (forceDir || direction != motors[0].dirState || direction != motors[1].dirState) {
      writeDir(motors[0], direction);
      writeDir(motors[1], direction);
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
    if (forceDir || direction != m.dirState) { writeDir(m, direction); continue; }
    m.acc += (uint32_t)(v > 0 ? v : -v);
    if (!justLow[i] && m.acc >= TICK_HZ) {
      m.acc -= TICK_HZ;
      digitalWrite(m.stepPin, HIGH);
      m.stepHigh = true;
      m.position += direction;
    }
  }
}

void rampMotor(Motor &m, float dt) {
  float step = rpmToSteps(accelRpmS) * dt;
  if (m.target > m.current + step)      m.current += step;
  else if (m.target < m.current - step) m.current -= step;
  else                                  m.current = m.target;
  m.speed = (int32_t)m.current;
}

void ramp(float dt) {
  if (!driversOn) {
    for (auto &m : motors) { m.current = 0; m.target = 0; m.speed = 0; }
  } else if (synced) {
    rampMotor(motors[0], dt);                 // motor 1 is the generator
    motors[1].current = motors[0].current;    // mirror for status
    motors[1].target = motors[0].target;
    motors[1].speed = 0;                      // unused in synced mode
  } else {
    rampMotor(motors[0], dt);
    rampMotor(motors[1], dt);
  }

  // Apply a pending mode switch once both motors stand still
  if (pendingMode >= 0 && motors[0].current == 0 && motors[1].current == 0) {
    for (auto &m : motors) { m.speed = 0; m.acc = 0; m.target = 0; }
    synced = (pendingMode == 1);
    pendingMode = -1;
    dirDirty = true;
    Serial.println(synced ? "I Mode: SYNCED" : "I Mode: SEPARATE");
  }
}

bool moving() { return motors[0].current != 0 || motors[1].current != 0; }

void emergencyStop() {
  for (auto &m : motors) { m.speed = 0; m.current = 0; m.target = 0; }
}

void setDrivers(bool on) {
  driversOn = on;
  for (auto &m : motors) digitalWrite(m.enPin, on ? LOW : HIGH);   // EN is active low
}

void handle(char* line) {
  char cmd[16] = {0};
  float a1 = 0, a2 = 0;
  int n = sscanf(line, "%15s %f %f", cmd, &a1, &a2);
  if (n < 1) return;
  String c = cmd;

  if (c == "hb") { lastHb = millis(); hbActive = true; return; }

  if (c == "speed") {
    if (n < 2) { Serial.println("E 'speed' needs a number, e.g. 'speed 6' or 'speed 1 6'"); return; }
    if (!driversOn) { Serial.println("E Drivers are OFF: motors cannot move. Turn them on first ('en 1')."); return; }
    if (pendingMode >= 0) { Serial.println("E Still switching mode: wait until both motors have stopped."); return; }
    float rpm = (n >= 3) ? a2 : a1;
    if (fabsf(rpm) > MAX_RPM) Serial.printf("W Speed %.1f rpm is above the limit, using %.0f rpm\n", rpm, rpm > 0 ? MAX_RPM : -MAX_RPM);
  }

  if (c == "speed" && n == 2) {
    float t = rpmToSteps(constrain(a1, -MAX_RPM, MAX_RPM));
    motors[0].target = t;
    motors[1].target = t;
  }
  else if (c == "speed" && n >= 3) {
    if (synced) { Serial.println("E Synced mode: one motor can't get its own speed. Use 'speed <rpm>' or switch with 'sync 0'."); return; }
    int i = (int)a1 - 1;
    if (i < 0 || i > 1) { Serial.printf("E Unknown motor %d: use 1 or 2\n", (int)a1); return; }
    motors[i].target = rpmToSteps(constrain(a2, -MAX_RPM, MAX_RPM));
  }
  else if (c == "sync") {
    if (n < 2) { Serial.println("E 'sync' needs 0 (separate) or 1 (synced)"); return; }
    int8_t want = (a1 != 0) ? 1 : 0;
    if (want == (synced ? 1 : 0) && pendingMode < 0) { Serial.println("OK"); return; }
    for (auto &m : motors) m.target = 0;     // ramp down, then switch (see ramp())
    pendingMode = want;
  }
  else if (c == "stop")   { for (auto &m : motors) m.target = 0; }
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
  }
  else if (c == "zero")   { motors[0].position = 0; motors[1].position = 0; }   // 32-bit writes are atomic
  else if (c == "invert") {
    int i = (int)a1 - 1;
    if (i < 0 || i > 1) { Serial.printf("E Unknown motor %d: use 1 or 2\n", (int)a1); return; }
    if (n < 3) { Serial.println("E 'invert' needs a motor and 0/1, e.g. 'invert 2 1'"); return; }
    if (moving()) { Serial.println("E Stop the motors before changing direction"); return; }
    motors[i].invert = (a2 != 0);
    dirDirty = true;
  }
  else { Serial.printf("E Unknown command '%s'. Valid: sync, speed, stop, estop, en, accel, invert, zero\n", cmd); return; }
  Serial.println("OK");
}

void setup() {
  Serial.begin(115200);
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
  Serial.printf("I Stepper test ready (mode: SYNCED), start-up reason: %s\n", why);
  if (r == ESP_RST_BROWNOUT) Serial.println("E The board restarted because its power dipped. Check the USB cable/port and that motor power is not shared with the ESP32.");
  if (r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT || r == ESP_RST_WDT) Serial.println("E The board restarted after a crash. Tell Claude what you did just before.");
}

void loop() {
  static char buf[64];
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

  // Safety net: control page gone -> stop immediately
  if (hbActive && millis() - lastHb > 1500) {
    hbActive = false;
    if (moving()) {
      emergencyStop();
      Serial.println("E Lost contact with the control page (no heartbeat for 1.5 s): motors stopped.");
    }
  }

  static uint32_t lastStatus = 0;
  if (millis() - lastStatus >= 100) {
    lastStatus = millis();
    Serial.printf("S {\"up\":%lu,\"on\":%s,\"accel\":%.0f,\"sync\":%s,\"switching\":%s,"
                  "\"m\":[{\"rpm\":%.1f,\"revs\":%.3f,\"inv\":%d},{\"rpm\":%.1f,\"revs\":%.3f,\"inv\":%d}]}\n",
      (unsigned long)(millis() / 1000), driversOn ? "true" : "false", accelRpmS,
      synced ? "true" : "false", pendingMode >= 0 ? "true" : "false",
      motors[0].current * 60.0f / STEPS_PER_REV, motors[0].position / STEPS_PER_REV, (int)motors[0].invert,
      motors[1].current * 60.0f / STEPS_PER_REV, motors[1].position / STEPS_PER_REV, (int)motors[1].invert);
  }
}
