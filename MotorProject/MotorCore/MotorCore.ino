// MotorCore: speed control for two motors on one Arduino Mega with one
// Dual G2 High-Power Motor Shield 24v18. The same sketch is meant to run on
// all three Megas (the master has its own shield too). Joystick, Bluetooth and
// the master/slave link get added later.
//
// Needs the SliceScheduler library, the Pololu DualG2HighPowerMotorShield
// library, and the PID.h / PID.cpp / MotorChannel.* files in this folder.
//
// Tasks (change the three periods below to change the rates):
//   fast   2 ms   fault check, both current readings and their filtering, overcurrent trip
//   medium 10 ms  split into 3 slices:  M1 control | M2 control | serial commands
//   slow   100 ms plotting, fault message
//
// Serial commands (115200 baud, send with Newline):
//   <enter>        start / stop            sel=1|2|b   choose motor(s) for the commands below
//   75             set speed in rpm        rpm=75      same thing
//   Kp= Ki= Kd= iForget= pidRate=          PID settings (per ms, as in your PID class)
//   Ke= R= Vo=                             motor model
//   tau=           slow current filter (rpm estimate only), seconds
//   ramp=          output ramp, counts per second (normal running AND shutdown)
//   rpmRamp=       speed-command ramp, rpm per second
//   limitA=        current limit per motor, amps (use a low value for torque-limited tests)
//   limitAGain= iTau=  limiter gain, and the fast current filter time constant (seconds)
//   limitV=        output voltage cap per motor, volts (24 = supply = no cap)
//   trip= tripT=   overcurrent trip: amps, and how long (seconds) it must last. The trip is
//                  separate from the limit: keep trip well above limit.
//   m  measure     p  plot on/off     t  task timing     r  clear a latched fault     h  help
//   Type any setting's name on its own (Kp, limitA, tau, rpm, sel ...) to read its value.
// m, t and h print one short line every 10 ms (never more than the Mega's 64-byte
// serial buffer holds), so they cannot hold up the fast task.

#include <DualG2HighPowerMotorShield.h>
#include <SliceScheduler.h>
#include "MotorChannel.h"

// Uncomment the version corresponding with the version of your shield.
//DualG2HighPowerMotorShield24v14 md;
//DualG2HighPowerMotorShield18v18 md;
DualG2HighPowerMotorShield24v18 md;
//DualG2HighPowerMotorShield18v22 md;

// ------------------------------------------------------------------ timing
const uint32_t FAST_US   = 2000UL;
const uint32_t MEDIUM_US = 10000UL;
const uint32_t SLOW_US   = 100000UL;
const float    FAST_S    = FAST_US   * 1.0e-6f;
const float    MEDIUM_S  = MEDIUM_US * 1.0e-6f;
const uint8_t  MEDIUM_SLICES = 3;
const uint8_t  SLOW_SLICES   = 10;     // 10 ms apart
const int      TX_ROOM       = 58;     // free TX bytes needed before a line is printed (longest line is about 55)

SliceScheduler sched;
int8_t idFast = -1, idMedium = -1, idSlow = -1;

// ------------------------------------------------------------------ state
const uint8_t NUM_MOTORS = 2;
MotorChannel motor[NUM_MOTORS];
float rpmTarget[NUM_MOTORS] = {0.0f, 0.0f};

bool    run = false;            // <enter> toggles
bool    plotOn = false;
bool    plotBusy = false;       // a plot line is part-way out
uint8_t sel = 0x03;             // motors the commands apply to: bit0 = M1, bit1 = M2
bool    faultLatched = false;
bool    faultM1 = false, faultM2 = false;
bool    faultOC = false;        // the latched fault is the software overcurrent trip

// Multi-line output (m, t, h) is printed one line per medium-task pass.
const uint8_t JOB_NONE = 0, JOB_MEASURE = 1, JOB_TIMING = 2, JOB_HELP = 3;
uint8_t printJob = JOB_NONE;
uint8_t printIdx = 0;
bool    statsResetPending = false;   // reset task timing stats from the slow task, never mid-print

// ------------------------------------------------------------------ driver helpers
static void driveMotor(uint8_t i, int cmd) {
  if (i == 0) md.setM1Speed(cmd);
  else        md.setM2Speed(cmd);
}

// f1/f2: the driver reported a fault.  o1/o2: the software overcurrent trip fired.
static void latchFault(bool f1, bool f2, bool o1, bool o2) {
  md.disableDrivers();
  faultLatched = true;
  faultM1 = f1 || o1;
  faultM2 = f2 || o2;
  faultOC = o1 || o2;
  run = false;
  for (uint8_t i = 0; i < NUM_MOTORS; i++) motor[i].stop();
}

static void clearFault() {
  if (md.getM1Fault() || md.getM2Fault()) {
    Serial.println(F("fault still present"));
    return;
  }
  md.enableDrivers();
  delay(2);                      // the drivers need up to 1 ms to wake
  for (uint8_t i = 0; i < NUM_MOTORS; i++) { motor[i].stop(); motor[i].clearTrip(); }
  faultOC = false;
  faultLatched = false;
  run = false;
  Serial.println(F("fault cleared, motors stopped. <enter> to run"));
}

// ------------------------------------------------------------------ tasks
// Fast task: nothing here may print or wait.
void fastTask() {
  bool f1 = md.getM1Fault();
  bool f2 = md.getM2Fault();
  if ((f1 || f2) && !faultLatched) latchFault(f1, f2, false, false);
  if (faultLatched) return;                     // drivers are off, nothing to measure

  motor[0].updateCurrent(md.getM1CurrentMilliamps() / 1000.0f, FAST_S);   // 1000.0f: float division
  motor[1].updateCurrent(md.getM2CurrentMilliamps() / 1000.0f, FAST_S);

  // Overcurrent trip, separate from the limiter. Checked every fast tick.
  bool o1 = motor[0].tripped();
  bool o2 = motor[1].tripped();
  if (o1 || o2) latchFault(false, false, o1, o2);
}

static void readSerial();
static void pumpOutput();

static void runMotor(uint8_t i) {
  if (faultLatched) return;
  motor[i].setTarget(run ? rpmTarget[i] : 0.0f);
  motor[i].step(MEDIUM_S);
  driveMotor(i, motor[i].cmd());
}

// Medium task, three slices 3.33 ms apart. Each motor still runs every 10 ms.
void mediumTask(uint8_t slice) {
  switch (slice) {
    case 0: runMotor(0); break;
    case 1: runMotor(1); break;
    case 2:
      // Print or read a command only when a whole line fits in the TX buffer
      // (empty = 63 free bytes), so a print can never block this slice.
      if (Serial.availableForWrite() < TX_ROOM) break;
      if (printJob != JOB_NONE) pumpOutput();   // one short line per 10 ms
      else if (!plotBusy) readSerial();         // commands wait for a job or a plot line to finish
      break;
  }
}

// Plot line, one field per slow slice (slices 0..7 of 10, i.e. 10 ms apart).
// The values are copied at slice 0 so all six belong to the same instant.
// While a line is in progress plotBusy blocks command input, so a command
// reply can never land in the middle of a plot line.
static void plotSlice(uint8_t slice) {
  static float I1, I2, r1, r2, f1, f2;
  static int   c1, c2;
  switch (slice) {
    case 0:
      I1 = motor[0].amps();   I2 = motor[1].amps();
      r1 = motor[0].rpmEst(); r2 = motor[1].rpmEst();
      c1 = motor[0].cmd();    c2 = motor[1].cmd();
      f1 = motor[0].ampsFast(); f2 = motor[1].ampsFast();
      Serial.print(F("I1:"));  Serial.print(I1, 3);  break;
    case 1: Serial.print(F(",I2:")); Serial.print(I2, 3); break;
    case 2: Serial.print(F(",r1:")); Serial.print(r1, 1); break;
    case 3: Serial.print(F(",r2:")); Serial.print(r2, 1); break;
    case 4: Serial.print(F(",c1:")); Serial.print(c1);    break;
    case 5: Serial.print(F(",c2:")); Serial.print(c2);    break;
    case 6: Serial.print(F(",f1:")); Serial.print(f1, 2); break;   // fast current
    case 7: Serial.print(F(",f2:")); Serial.println(f2, 2); plotBusy = false; break;
  }
}

// Slow task: 100 ms period, 10 slices. Slice 0 does housekeeping and starts a plot line.
void slowTask(uint8_t slice) {
  if (slice == 0) {
    if (statsResetPending) {           // after a 't' has finished printing
      sched.resetStats();
      statsResetPending = false;
    }
    if (faultLatched) {
      Serial.print(F("FAULT"));
      if (faultOC) Serial.print(F(" OVERCURRENT"));
      if (faultM1) Serial.print(F(" M1"));
      if (faultM2) Serial.print(F(" M2"));
      Serial.println(F(" - send r to clear"));
      return;
    }
    plotBusy = plotOn && printJob == JOB_NONE;
  }
  if (plotBusy) plotSlice(slice);
}

// ------------------------------------------------------------------ commands
struct Var {
  const char* name;
  float MotorSettings::*field;
  float lo;
  float hi;
};

const Var VARS[] = {
  {"Kp",      &MotorSettings::Kp,               0.0f,     10.0f},
  {"Ki",      &MotorSettings::Ki,               0.0f,     1.0f},
  {"Kd",      &MotorSettings::Kd,               0.0f,     1.0f},
  {"iForget", &MotorSettings::iForget,          0.0f,     1.0f},
  {"pidRate", &MotorSettings::pidRateLim,       0.00001f, 10.0f},
  {"Ke",      &MotorSettings::Ke,               0.01f,    1.0f},
  {"R",       &MotorSettings::R,                0.01f,    20.0f},
  {"Vo",      &MotorSettings::V0,               0.0f,     3.0f},
  {"tau",     &MotorSettings::currentTauS,      0.001f,   60.0f},
  {"ramp",    &MotorSettings::rampCountsPerSec, 1.0f,     4000.0f},
  {"rpmRamp", &MotorSettings::rpmRampPerSec,    1.0f,     100000.0f},
  {"limitA",      &MotorSettings::currentLimitA, 0.1f,     40.0f},     // amps (also the test torque limit)
  {"limitAGain",  &MotorSettings::limGain,       0.01f,    5.0f},
  {"limitV",      &MotorSettings::limitV,        0.1f,     60.0f},    // volts: output voltage cap
  {"iTau",    &MotorSettings::ampsFastTauS,     0.002f,   1.0f},      // fast current filter, seconds
  {"trip",    &MotorSettings::tripAmps,         1.0f,     60.0f},     // amps
  {"tripT",   &MotorSettings::tripTimeS,        0.01f,    10.0f},     // seconds
};
const uint8_t NUM_VARS = sizeof(VARS) / sizeof(VARS[0]);

static void printSel() {
  if (sel == 0x03) Serial.print(F("1+2"));
  else if (sel == 0x01) Serial.print(F("1"));
  else Serial.print(F("2"));
}

static void setTargets(float rpm) {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    if (sel & (1 << i)) {
      rpmTarget[i] = constrain(rpm, -motor[i].s.rpmMax, motor[i].s.rpmMax);
    }
  }
  Serial.print(F("rpm target = ")); Serial.print(rpm, 1);
  Serial.print(F(" on motor ")); printSel(); Serial.println();
}

// A name typed on its own ("Kp", "limitA", "rpm", "sel") prints the current value for
// both motors. Returns false if the name is not known. One line, under 58 bytes.
static bool queryVariable(const char* name) {
  if (strcmp(name, "sel") == 0) {
    Serial.print(F("motor selection = ")); printSel(); Serial.println();
    return true;
  }
  if (strcmp(name, "rpm") == 0) {
    Serial.print(F("rpm target: M1=")); Serial.print(rpmTarget[0], 1);
    Serial.print(F(" M2="));            Serial.println(rpmTarget[1], 1);
    return true;
  }
  for (uint8_t k = 0; k < NUM_VARS; k++) {
    if (strcmp(name, VARS[k].name) == 0) {
      Serial.print(name); Serial.print(F(": M1=")); Serial.print(motor[0].s.*(VARS[k].field), 5);
      Serial.print(F(" M2="));                      Serial.println(motor[1].s.*(VARS[k].field), 5);
      return true;
    }
  }
  return false;
}

static void setVariable(const char* name, float v) {
  for (uint8_t k = 0; k < NUM_VARS; k++) {
    if (strcmp(name, VARS[k].name) == 0) {
      float val = constrain(v, VARS[k].lo, VARS[k].hi);
      for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        if (sel & (1 << i)) {
          motor[i].s.*(VARS[k].field) = val;
          motor[i].applySettings();
        }
      }
      Serial.print(name); Serial.print(F(" = ")); Serial.print(val, 5);
      Serial.print(F(" on motor ")); printSel(); Serial.println();
      return;
    }
  }
  Serial.println(F("Unknown variable"));
}

// Each *Line() function prints ONE line shorter than 64 bytes and returns true,
// or returns false when there are no more lines.
static bool measureLine(uint8_t i) {
  if (i >= 2 * NUM_MOTORS) return false;
  if (i >= NUM_MOTORS) {                     // second pair of lines: current limiting
    uint8_t k = i - NUM_MOTORS;
    Serial.print(F("M")); Serial.print(k + 1);
    Serial.print(F(" If=")); Serial.print(motor[k].ampsFast(), 2);
    Serial.print(F(" lim=")); Serial.print(motor[k].limitFrac(), 2);
    Serial.print(F(" Ilim=")); Serial.print(motor[k].limitA(), 1);
    Serial.print(F(" trip=")); Serial.println(motor[k].tripTimer(), 2);
    return true;
  }
  Serial.print(F("M")); Serial.print(i + 1);
  Serial.print(F(" t=")); Serial.print(rpmTarget[i], 1);
  Serial.print(F(" c=")); Serial.print(motor[i].rpmCmd(), 1);
  Serial.print(F(" e=")); Serial.print(motor[i].rpmEst(), 1);
  Serial.print(F(" I=")); Serial.print(motor[i].amps(), 3);
  Serial.print(F(" pid=")); Serial.print(motor[i].pidOut(), 3);
  Serial.print(F(" out=")); Serial.println(motor[i].cmd());
  return true;
}

// Task timing in microseconds since the last 't': worst start lateness, worst run time, overruns.
static bool timingLine(uint8_t i) {
  static const char* const names[3] = {"fast  ", "medium", "slow  "};
  if (i >= 3) return false;
  int8_t id = (i == 0) ? idFast : (i == 1) ? idMedium : idSlow;
  Serial.print(names[i]);
  Serial.print(F(": late ")); Serial.print(sched.maxLateUs(id));
  Serial.print(F(" run ")); Serial.print(sched.maxRunUs(id));
  Serial.print(F(" over ")); Serial.println(sched.overrunCount(id));
  return true;
}

static bool helpLine(uint8_t i) {
  switch (i) {
    case 0: Serial.println(F("<enter> run/stop | sel=1|2|b | 75 or rpm=75")); return true;
    case 1: Serial.println(F("Kp= Ki= Kd= iForget= pidRate= | Ke= R= Vo=")); return true;
    case 2: Serial.println(F("tau= ramp= rpmRamp= (all per second)")); return true;
    case 3: Serial.println(F("limitA= limitAGain= iTau= (amps)  limitV= (volts)")); return true;
    case 4: Serial.println(F("trip= tripT=  (overcurrent trip, amps / s)")); return true;
    case 5: Serial.println(F("m measure | p plot | t timing (us) | r clear fault")); return true;
    case 6: Serial.println(F("a name alone (Kp, limitA, rpm, sel...) shows its value")); return true;
  }
  return false;
}

static void startJob(uint8_t job) {
  printJob = job;
  printIdx = 0;
}

// Called once per medium-task pass while a job is pending: print the next line.
static void pumpOutput() {
  bool printed = false;
  switch (printJob) {
    case JOB_MEASURE: printed = measureLine(printIdx); break;
    case JOB_TIMING:  printed = timingLine(printIdx);  break;
    case JOB_HELP:    printed = helpLine(printIdx);    break;
  }
  if (printed) {
    printIdx++;
  } else {
    if (printJob == JOB_TIMING) statsResetPending = true;   // reset later, from the slow task
    printJob = JOB_NONE;
  }
}

static bool isNumber(const char* s) {
  bool digit = false;
  if (*s == '-' || *s == '+') s++;
  for (; *s; s++) {
    if (*s >= '0' && *s <= '9') digit = true;
    else if (*s != '.') return false;
  }
  return digit;
}

static void handleCommand(char* cmd) {
  while (*cmd == ' ') cmd++;                              // trim
  size_t n = strlen(cmd);
  while (n > 0 && cmd[n - 1] == ' ') cmd[--n] = '\0';

  if (n == 0) {
    if (faultLatched) { Serial.println(F("fault latched, send r")); return; }
    run = !run;
    Serial.print(F("run = ")); Serial.println(run);
  } else if (strcmp(cmd, "m") == 0) {
    startJob(JOB_MEASURE);
  } else if (strcmp(cmd, "p") == 0) {
    plotOn = !plotOn;
    Serial.println(plotOn ? F("Plot on") : F("Plot off"));
  } else if (strcmp(cmd, "t") == 0) {
    startJob(JOB_TIMING);
  } else if (strcmp(cmd, "r") == 0) {
    clearFault();
  } else if (strcmp(cmd, "h") == 0) {
    startJob(JOB_HELP);
  } else if (isNumber(cmd)) {
    setTargets(atof(cmd));
  } else {
    char* eq = strchr(cmd, '=');
    if (!eq) {                                            // a name alone: show its value
      if (!queryVariable(cmd)) Serial.println(F("Unknown command, h for help"));
      return;
    }
    *eq = '\0';
    const char* name = cmd;
    const char* val = eq + 1;
    if (strcmp(name, "sel") == 0) {
      if (*val == '1') sel = 0x01;
      else if (*val == '2') sel = 0x02;
      else if (*val == 'b') sel = 0x03;
      else { Serial.println(F("sel=1, sel=2 or sel=b")); return; }
      Serial.print(F("motor selection = ")); printSel(); Serial.println();
    } else if (strcmp(name, "rpm") == 0) {
      setTargets(atof(val));
    } else {
      setVariable(name, atof(val));
    }
  }
}

// Non-blocking line reader (replaces readStringUntil, which can stall up to 1 s).
// At most ONE command is handled per call, and only when the TX buffer has room
// for the reply, so queued commands can never make a slice wait on the serial port.
static void readSerial() {
  static char buf[40];
  static uint8_t n = 0;
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[n] = '\0';
      n = 0;
      handleCommand(buf);
      return;                                 // the rest waits for the next pass (10 ms)
    } else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    } else {
      n = 0;                                  // too long: drop it
    }
  }
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200);
  delay(2000);   // give time for the serial monitor to start

  Serial.println(F("SETUP START"));
  Serial.println(F("Dual G2 High Power Motor Shield, two motors"));
  for (uint8_t i = 0; helpLine(i); i++) {}      // blocking prints are fine in setup()

  md.init();
  delay(2);                       // The drivers require a maximum of 1ms to elapse when brought out of sleep mode.
  md.calibrateCurrentOffsets();   // motors must be at rest here
  delay(2);

  // Uncomment to flip a motor's direction:
  //md.flipM1(true);
  //md.flipM2(true);

  md.enableDrivers();
  delay(2);

  for (uint8_t i = 0; i < NUM_MOTORS; i++) motor[i].begin();

  idFast   = sched.addTask(fastTask, FAST_US);
  idMedium = sched.addSlicedTask(mediumTask, MEDIUM_US, MEDIUM_SLICES, 1000);   // 1 ms phase: off the fast ticks
  idSlow   = sched.addSlicedTask(slowTask, SLOW_US, SLOW_SLICES, 5000);
  if (idFast < 0 || idMedium < 0 || idSlow < 0) {
    md.disableDrivers();
    Serial.println(F("scheduler setup failed"));
    while (1);
  }
  sched.begin();                  // last thing in setup()
  Serial.println(F("ready"));
}

void loop() {
  sched.run();                    // no delay() or other blocking calls in here
}
