// MotorCore: speed control for two motors on one Arduino Mega with one
// Dual G2 High-Power Motor Shield 24v18. The same sketch runs on all three Megas
// (the master has its own shield too). Joystick and Bluetooth get added later.
//
// ROLE (set below, one line):
//   ROLE_STANDALONE  one board on its own, as before. Speed comes from the serial commands.
//   ROLE_SLAVE       takes speed targets and current budgets from the master on Serial3
//                    (TX3 = pin 14, RX3 = pin 15) and reports its currents and faults back.
//                    If the master goes quiet for 100 ms it ramps to 0 rpm.
//   ROLE_MASTER      runs its own two motors (M1, M2) and sends commands to slave 1 on Serial2
//                    (TX2 = 16, RX2 = 17) and slave 2 on Serial1 (TX1 = 18, RX1 = 19):
//                    M3, M4 = slave 1 L, R and M5, M6 = slave 2 L, R. Crossed wiring: master TX
//                    to slave RX and master RX to slave TX, common GND.
//                    Any fault (a driver fault or overcurrent trip on any board, or a lost link
//                    while running) ramps all six motors to 0. Clear it with r on the master.
//
// Needs the Pololu DualG2HighPowerMotorShield library installed in the Arduino IDE. Everything
// else is in the src/ folder next to this file: MotorChannel.*, PID.*, SliceScheduler/ and
// MotorLink/ (the IDE compiles src/ and its subfolders along with the sketch).
//
// Tasks (change the three periods below to change the rates):
//   fast   2 ms   fault check, both current readings and their filtering, overcurrent trip
//   medium 10 ms  split into 4 slices:  link | M1 control | M2 control | serial commands
//   slow   100 ms plotting, fault message
//
// Serial commands (115200 baud, send with Newline):
//   <enter>        start / stop            sel=1|2|b   choose motor(s) for the commands below
//   75             set speed in rpm        rpm=75      same thing
//   Kp= Ki= Kd= iForget= pidRate=          PID settings (per ms, as in your PID class)
//   Ke= R= Vo=                             motor model (feedforward = Vo + Ke*rpm + ffRI*R*I)
//   ffRI=          share of the R*I load term in the feedforward (1 = full, 0 = off). The term is released while the
//                  speed command is coming down and eased back in at riSlew= (per second)
//   iBurst=        1..32: average that many current readings just before each motor's step and feed the slow
//                  filter (tau) from them (1 = off). Shorter tau is possible with less noise. Check timing with t.
//   tau=           slow current filter (rpm estimate only), seconds
//   rampInc= rampDec=  output ramp away from / toward zero, counts per second (ramp= sets both; Dec is also the
//                  shutdown and fault ramp)
//   rpmRampInc= rpmRampDec=  speed-command ramp away from / toward zero, rpm per second (rpmRamp= sets both)
//   limitA=        current limit per motor, amps (use a low value for torque-limited tests)
//   limitAGain= iTau=  limiter gain, and the fast current filter time constant (seconds)
//   limitV=        output voltage cap per motor, volts (24 = supply = no cap)
//   trip= tripT=   overcurrent trip: amps, and how long (seconds) it must last. The trip is
//                  separate from the limit: keep trip well above limit.
//   psel=0|1|2     plot type: 0 normal, 1 = M1 PID plot, 2 = M2 PID plot (rc r e c p i d f); pscale= multiplies e p i d
//   m  measure     p  plot on/off     t  task timing     r  clear a latched fault     h  every setting with its value (paste it back to me)     ?  command list
//   Type any setting's name on its own (Kp, limitA, tau, rpm, sel ...) to read its value.
// HC-05 joystick (master and standalone; the slaves have none): sel=d makes it drive the machine. X and Y
//   become a left speed (M1; master: also M3, M5) and a right speed (M2; master: also M4, M6). It is the
//   default (START_IN_DRIVE). pctSpin=0.1..1 sets the spin speed, joyCurve= and spinCurve= shape the
//   response, joyDead= is the centre dead band in percent; type a name alone to read it, "drive" shows
//   the output. With sel=1, 2, b or a the stick's Y alone sets one speed for the selected motors.
// Master only: sel=1..6 picks one motor (3-6 are on the slaves), sel=a picks all six, and
//   totalA= sets the total current budget for all six motors in amps (0 = off). The budget is
//   shared by giving each motor its own measured current plus an equal share of the headroom.
//   Settings such as Kp or limitA belong to the board they are typed into: tune a slave's
//   motors on that slave's USB port. On a slave, run and speed come from the master.
// m, t and h print one short line every 10 ms (never more than the Mega's 64-byte
// serial buffer holds), so they cannot hold up the fast task.

// ---- DO NOT EDIT these three numbers. They must all be different. Edit only the ROLE line below.
#define ROLE_STANDALONE 0
#define ROLE_MASTER     1
#define ROLE_SLAVE      2
// ---- Edit these two lines:
#ifndef ROLE
#define ROLE ROLE_STANDALONE        // <<< this board's role: ROLE_STANDALONE, ROLE_MASTER or ROLE_SLAVE
#endif
#ifndef SLAVES_CONNECTED
#define SLAVES_CONNECTED 2          // <<< master only: how many slaves are wired up, 1 or 2
#endif
// ---- checks (a wrong setting stops here with a clear message instead of a confusing compile error)
#if (ROLE_STANDALONE == ROLE_MASTER) || (ROLE_MASTER == ROLE_SLAVE) || (ROLE_STANDALONE == ROLE_SLAVE)
#error "ROLE_STANDALONE, ROLE_MASTER and ROLE_SLAVE must be three different numbers (0, 1, 2). Change only the '#define ROLE ...' line."
#endif
#if (ROLE != ROLE_STANDALONE) && (ROLE != ROLE_MASTER) && (ROLE != ROLE_SLAVE)
#error "ROLE must be ROLE_STANDALONE, ROLE_MASTER or ROLE_SLAVE."
#endif
#ifndef START_RUNNING
#define START_RUNNING 1             // <<< 1 = run switches on by itself at power-up (a master waits until every slave answers)
#endif
#ifndef START_IN_DRIVE
#define START_IN_DRIVE 1            // <<< 1 = start in joystick drive mode (the same as typing sel=d). Not used on a slave
#endif
#if (SLAVES_CONNECTED < 1) || (SLAVES_CONNECTED > 2)
#error "SLAVES_CONNECTED must be 1 or 2."
#endif

#ifndef CONSOLE_BT
#define CONSOLE_BT 0                // <<< 1 = a second HC-05 on Serial1 also takes commands and shows replies (USB keeps working)
#endif
#ifndef CONSOLE_STATE_PIN
#define CONSOLE_STATE_PIN 23        // <<< console HC-05 STATE wire (-1 = not wired, no link check)
#endif
#if CONSOLE_BT && (ROLE == ROLE_SLAVE)
#error "CONSOLE_BT is not available on a slave (its Serial3 is the link to the master)."
#endif
#if CONSOLE_BT && (ROLE == ROLE_MASTER) && (SLAVES_CONNECTED > 1)
#error "CONSOLE_BT needs Serial1, which a master with 2 slaves uses for slave 2. Use SLAVES_CONNECTED 1 or CONSOLE_BT 0."
#endif

#include <DualG2HighPowerMotorShield.h>   // installed Arduino library
#include "src/SliceScheduler/SliceScheduler.h"   // everything of ours lives in this sketch's src folder
#include "src/MotorLink/MotorLink.h"             // (the IDE builds src and its subfolders automatically)
#include "src/MotorChannel.h"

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
const uint8_t  MEDIUM_SLICES = 4;
const uint8_t  SLOW_SLICES   = 10;     // 10 ms apart
const int      TX_ROOM       = 58;     // free TX bytes needed before a line is printed (longest line is about 55)

// Every reply and plot line goes through Con: USB (Serial) always, plus the console HC-05 (Serial1)
// when CONSOLE_BT is 1. Free TX room is the smaller of the two, so a print never blocks.
struct ConsoleOut {
  template <typename... A> void print(A... a)   { Serial.print(a...);   
#if CONSOLE_BT
    Serial1.print(a...);
#endif
  }
  template <typename... A> void println(A... a) { Serial.println(a...);
#if CONSOLE_BT
    Serial1.println(a...);
#endif
  }
  int availableForWrite() {
    int n = Serial.availableForWrite();
#if CONSOLE_BT
    int m = Serial1.availableForWrite();
    if (m < n) n = m;
#endif
    return n;
  }
};
static ConsoleOut Con;
const uint32_t LINK_TIMEOUT_MS = 100;  // no valid packet for this long = link lost

SliceScheduler sched;
int8_t idFast = -1, idMedium = -1, idSlow = -1;

// ------------------------------------------------------------------ state
const uint8_t NUM_MOTORS = 2;
MotorChannel motor[NUM_MOTORS];
float rpmTarget[NUM_MOTORS] = {0.0f, 0.0f};

#if ROLE == ROLE_MASTER
const uint8_t NUM_SLAVES = SLAVES_CONNECTED;      // 1 or 2 (slave 1 = Serial2, slave 2 = Serial1)
const uint8_t NUM_SEL    = NUM_MOTORS + 2 * NUM_SLAVES;       // M1..M6
#else
const uint8_t NUM_SEL    = NUM_MOTORS;
#endif
const uint8_t SEL_ALL = (uint8_t)((1 << NUM_SEL) - 1);

bool    run = false;            // <enter> toggles (a slave is always "running": the master decides)
bool    plotOn = false;
uint8_t psel = 0;               // plot type: 0 = currents/rpm/cmd (default), 1 = M1 PID plot, 2 = M2 PID plot
float   pscale = 1.0f;          // multiplies e, p, i, d in the PID plot
bool    plotBusy = false;       // a plot line is part-way out
uint8_t sel = 0x03;             // motors the commands apply to: bit0 = M1 ... (master: bit5 = M6)
bool    driveMode = false;      // master, sel=d: the joystick drives the machine (left M1,3,5 / right M2,4,6); sel is then "all"
bool    faultLatched = false;
bool    faultM1 = false, faultM2 = false;
bool    faultOC = false;        // the latched fault is the software overcurrent trip

#if ROLE == ROLE_MASTER
// Master only. M3, M4 = slave 1 (L, R), M5, M6 = slave 2 (L, R).
MotorLink slaveLink[NUM_SLAVES] = {
  MotorLink(Serial2, LINK_TIMEOUT_MS)
#if SLAVES_CONNECTED > 1
  , MotorLink(Serial1, LINK_TIMEOUT_MS)
#endif
};
float   remoteRpm[2 * NUM_SLAVES] = {0};               // speed targets of the slave motors
float   slaveAmps[2 * NUM_SLAVES] = {0};               // their last reported fast currents
uint8_t slaveFlags[NUM_SLAVES] = {0};                  // their last reported status flags
float   lastBudget[NUM_SEL] = {0};                     // budgets sent last time, amps
float   totalA = 0.0f;                                 // total current budget, amps. 0 = off
const float BUDGET_MIN_A = 1.0f;                       // no motor is budgeted below this
uint8_t remoteFault = 0;        // latched: bit k = slave k reported a fault, bit 2+k = link to slave k lost
uint8_t clearReq = 0;           // command packets still to carry the "clear fault" flag
uint8_t clearTries = 0;         // link passes left to wait for the remote faults to go away
bool    remoteClearedMsg = false;
bool    runPending = (START_RUNNING != 0);   // auto-start: run switches on once every slave answers (never before)
bool    autoRunMsg = false;
bool    clearFailedMsg = false;
#endif
#if ROLE == ROLE_SLAVE
MotorLink masterLink(Serial3, LINK_TIMEOUT_MS);
#endif

// Multi-line output (m, t, h) is printed one line per medium-task pass.
const uint8_t JOB_NONE = 0, JOB_MEASURE = 1, JOB_TIMING = 2, JOB_HELP = 3, JOB_VALUES = 4;
uint8_t printJob = JOB_NONE;
uint8_t printIdx = 0;
bool    statsResetPending = false;   // reset task timing stats from the slow task, never mid-print

// ------------------------------------------------------------------ driver helpers
static void driveMotor(uint8_t i, int cmd) {
  if (i == 0) md.setM1Speed(cmd);
  else        md.setM2Speed(cmd);
}

// What the board saw at the instant a fault latched, so the cause can be told apart:
//   DRIVER FLT    the Pololu FLT line was low (short circuit, undervoltage or over-temperature)
//   SOFTWARE TRIP the fast current stayed above trip= for tripT
// plus the fast current, the slow average, the highest single 2 ms reading since the run started, the
// command and the limiter state. Printed once after the fault (3 lines); the command  fault  prints it again.
struct FaultSnap {
  bool valid; bool f1, f2, o1, o2; uint16_t lowMs;
  float fast[2], avg[2], pk[2], lim[2], limA[2]; int cmd[2];
};
static FaultSnap fsnap = {};
static uint8_t   faultInfoStep = 0;               // 0 = nothing to print, 1..3 = next line
static float     rawPk[2] = {0.0f, 0.0f};         // highest raw current reading since start / clear, amps
static bool      faultLineSeen = false;           // the FAULT line has been printed once, the report may follow
static uint16_t  fltTicks = 0;                    // how long FLT has been low, in fast ticks

// f1/f2: the driver reported a fault.  o1/o2: the software overcurrent trip fired.
static void latchFault(bool f1, bool f2, bool o1, bool o2) {
  fsnap.valid = true; fsnap.f1 = f1; fsnap.f2 = f2; fsnap.o1 = o1; fsnap.o2 = o2;
  fsnap.lowMs = (uint16_t)((uint32_t)fltTicks * FAST_US / 1000UL);
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    fsnap.fast[i] = motor[i].ampsFast(); fsnap.avg[i] = motor[i].amps(); fsnap.pk[i] = rawPk[i];
    fsnap.lim[i] = motor[i].limitFrac(); fsnap.limA[i] = motor[i].limitA(); fsnap.cmd[i] = motor[i].cmd();
  }
  faultInfoStep = 1; faultLineSeen = false;
  md.disableDrivers();
  faultLatched = true;
#if ROLE == ROLE_MASTER
  runPending = false;
#endif
  faultM1 = f1 || o1;
  faultM2 = f2 || o2;
  faultOC = o1 || o2;
  run = false;
  for (uint8_t i = 0; i < NUM_MOTORS; i++) motor[i].stop();
}

static void clearFault() {
  if (md.getM1Fault() || md.getM2Fault()) {
    Con.println(F("fault still present"));
    return;
  }
  md.enableDrivers();
  delay(2);                      // the drivers need up to 1 ms to wake
  for (uint8_t i = 0; i < NUM_MOTORS; i++) { motor[i].stop(); motor[i].clearTrip(); }
  faultOC = false;
  faultLatched = false;
  rawPk[0] = rawPk[1] = 0.0f;
  run = false;
  Con.println(F("fault cleared, motors stopped. <enter> to run"));
}

// ------------------------------------------------------------------ tasks
// Fast task: nothing here may print or wait.
// The driver's FLT line is not latched by the driver itself (it switches its outputs off and recovers).
// faultMs = 0: a fault is latched at once (default 20). faultMs > 0: FLT must stay low that long
// (milliseconds, in 2 ms steps) before the sketch latches it, so a brief dip is ridden through.
float   faultMs = 20.0f;

// Burst current sampling (iBurst readings averaged right before each motor's step). 1 = off (default).
uint8_t iBurst = 32;
const uint8_t IBURST_MAX = 32;
static void applyBurstMode() {
  for (uint8_t i = 0; i < 2; i++) motor[i].setBurstMode(iBurst > 1);
#ifdef ADCSRA
  ADCSRA = (ADCSRA & ~0x07) | (iBurst > 1 ? 0x05 : 0x07);    // ADC clock /32 (26 us per reading) in burst mode, /128 (Arduino default) otherwise
#endif
}

void fastTask() {
  bool f1 = md.getM1Fault();
  bool f2 = md.getM2Fault();
  if (f1 || f2) { if (fltTicks < 60000) fltTicks++; } else fltTicks = 0;
  if ((f1 || f2) && !faultLatched && (float)fltTicks * FAST_US * 1.0e-3f >= faultMs) latchFault(f1, f2, false, false);
  if (faultLatched) return;                     // drivers are off, nothing to measure

  float raw0 = md.getM1CurrentMilliamps() / 1000.0f;                      // 1000.0f: float division
  float raw1 = md.getM2CurrentMilliamps() / 1000.0f;
  if (raw0 > rawPk[0]) rawPk[0] = raw0;
  if (raw1 > rawPk[1]) rawPk[1] = raw1;
  motor[0].updateCurrent(raw0, FAST_S);
  motor[1].updateCurrent(raw1, FAST_S);

  // Overcurrent trip, separate from the limiter. Checked every fast tick.
  bool o1 = motor[0].tripped();
  bool o2 = motor[1].tripped();
  if (o1 || o2) latchFault(false, false, o1, o2);
}

static void readSerial();
static void pumpOutput();
static void clearFault();

#if ROLE == ROLE_MASTER
// ---- master link service, medium slice 0 ----
// Each motor's budget is its own measured current plus an equal share of whatever headroom
// the total budget has left. If the six together are over the total, every motor is pulled
// down by the same amount, and the sum settles at totalA. With totalA = 0 there is no budget.
// A slave is healthy when its status packets arrive here AND it reports that it hears our commands.
static bool slaveHealthy(uint8_t k) {
  return slaveLink[k].linkOk() && !(slaveFlags[k] & LINK_ST_NO_COMMAND);
}

static void computeBudgets() {
  float I[NUM_SEL];
  I[0] = motor[0].ampsFast();
  I[1] = motor[1].ampsFast();
  for (uint8_t i = 0; i < 2 * NUM_SLAVES; i++) I[NUM_MOTORS + i] = slaveAmps[i];
  float head = 0.0f;
  if (totalA > 0.0f) {
    float sum = 0.0f;
    for (uint8_t i = 0; i < NUM_SEL; i++) sum += I[i];
    head = (totalA - sum) / (float)NUM_SEL;
  }
  for (uint8_t i = 0; i < NUM_SEL; i++) {
    float b = LINK_NO_BUDGET;
    if (totalA > 0.0f) {
      b = I[i] + head;
      if (b < BUDGET_MIN_A) b = BUDGET_MIN_A;
      if (b > 900.0f) b = 900.0f;
    }
    lastBudget[i] = b;
  }
}

static void linkService() {
  // 1) what the slaves report
  for (uint8_t k = 0; k < NUM_SLAVES; k++) {
    if (slaveLink[k].poll() & MotorLink::GOT_STATUS) {
      const LinkStatus& st = slaveLink[k].status();
      slaveAmps[2 * k]     = st.amps[0];
      slaveAmps[2 * k + 1] = st.amps[1];
      slaveFlags[k]        = st.flags;
    }
  }

  // auto-start: only when every slave answers in both directions and nothing is faulted
  if (runPending) {
    bool all = !faultLatched && remoteFault == 0;
    for (uint8_t k = 0; k < NUM_SLAVES; k++) if (!slaveHealthy(k)) all = false;
    if (all) { run = true; runPending = false; autoRunMsg = true; }
  }

  // 2) faults: a slave reports one, or a link is lost while running. Both latch.
  //    "Link lost" covers both directions: no status arriving here (cable from the slave), or the
  //    slave saying it hears no commands (cable to the slave).
  uint8_t before = remoteFault;
  for (uint8_t k = 0; k < NUM_SLAVES; k++) {
    bool up = slaveHealthy(k);
    if (slaveLink[k].linkOk() && (slaveFlags[k] & LINK_ST_FAULT)) remoteFault |= (uint8_t)(1 << k);
    if (run && !up)                                               remoteFault |= (uint8_t)(4 << k);
  }
  if (remoteFault != before) run = false;          // all six motors ramp down
  if (remoteFault) runPending = false;             // a fault cancels a waiting auto-start; it does not restart after r

  // 3) clearing: r asked for it. Done once every link is up and no slave reports a fault.
  if (clearTries > 0) {
    clearTries--;
    bool ok = true;
    for (uint8_t k = 0; k < NUM_SLAVES; k++) {
      if (!slaveHealthy(k) || (slaveFlags[k] & LINK_ST_FAULT)) ok = false;
    }
    if (ok && clearReq == 0) {
      remoteFault = 0;
      clearTries = 0;
      remoteClearedMsg = true;
    } else if (clearTries == 0) {
      clearFailedMsg = true;                       // gave up after 1 s: still faulted, or a slave not answering
    }
  }

  // 4) budgets and commands
  computeBudgets();
  for (uint8_t i = 0; i < NUM_MOTORS; i++) motor[i].setBudgetLimit(lastBudget[i]);
  bool go = run && !faultLatched && remoteFault == 0;
  for (uint8_t k = 0; k < NUM_SLAVES; k++) {
    LinkCommand c;
    c.rpm[0]     = go ? remoteRpm[2 * k]     : 0.0f;
    c.rpm[1]     = go ? remoteRpm[2 * k + 1] : 0.0f;
    c.budgetA[0] = lastBudget[NUM_MOTORS + 2 * k];
    c.budgetA[1] = lastBudget[NUM_MOTORS + 2 * k + 1];
    c.flags      = clearReq > 0 ? LINK_CMD_CLEAR_FAULT : 0;
    slaveLink[k].sendCommand(c);                   // skipped, never blocked, if the TX buffer is full
  }
  if (clearReq > 0) clearReq--;
}
#endif

#if ROLE == ROLE_SLAVE
// ---- slave link service, medium slice 0 ----
static void linkService() {
  if (masterLink.poll() & MotorLink::GOT_COMMAND) {
    const LinkCommand& c = masterLink.command();
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
      rpmTarget[i] = c.rpm[i];
      motor[i].setBudgetLimit(c.budgetA[i]);
    }
    if ((c.flags & LINK_CMD_CLEAR_FAULT) && faultLatched && Con.availableForWrite() >= TX_ROOM) clearFault();
  }
  if (!masterLink.linkOk()) {                      // failsafe: no master, no speed
    for (uint8_t i = 0; i < NUM_MOTORS; i++) rpmTarget[i] = 0.0f;
  }
  run = !faultLatched;                             // the master decides the speed, so always "running"

  LinkStatus st;
  st.amps[0] = motor[0].ampsFast();
  st.amps[1] = motor[1].ampsFast();
  st.flags = 0;
  if (faultLatched) {
    st.flags |= LINK_ST_FAULT;
    if (faultOC) st.flags |= LINK_ST_OVERCURRENT;
    if (faultM1) st.flags |= LINK_ST_M1;
    if (faultM2) st.flags |= LINK_ST_M2;
  }
  if (motor[0].limitFrac() < 0.98f || motor[1].limitFrac() < 0.98f) st.flags |= LINK_ST_LIMITING;
  if (!masterLink.linkOk()) st.flags |= LINK_ST_NO_COMMAND;      // tells the master our receive side is dead
  masterLink.sendStatus(st);
}
#endif

#if ROLE != ROLE_SLAVE
static void applyTargets(float rpm);
// ---- HC-05 joystick (master only) ----
// The phone app sends text lines "JOYSTICK:<x>,<y>" (x, y = -100..100). The Y position sets
// the speed target of the selected motors: full forward = +rpmMax, full back = -rpmMax, with a
// small dead band around the centre. It only sets targets; <enter> still starts and stops.
// The app only sends while the stick MOVES, so silence does not mean the link is gone. The link
// is watched with the HC-05's STATE pin instead (high = a phone is connected), read once per slow
// pass (100 ms). If it stays low for JOY_LOST_TICKS passes the target goes to 0. Wire HC-05 STATE
// to BT_STATE_PIN; with BT_STATE_PIN = -1 there is no link check at all (no failsafe).
// Typed rpm commands still work (they last until the stick next moves). joy=0 switches the
// joystick off, joy=1 on.
#define BT Serial3                           // HC-05: TX3 = 14 -> HC-05 RXD (via divider), RX3 = 15 <- HC-05 TXD
const uint32_t BT_BAUD        = 9600;        // HC-05 data-mode default
#ifndef BT_STATE_PIN
#define BT_STATE_PIN 22                      // <<< HC-05 STATE pin goes here (-1 = not wired)
#endif
const uint8_t  JOY_LOST_TICKS = 3;           // slow passes (100 ms each) of STATE low before the joystick stops
const uint32_t BT_LINE_IDLE_MS = 30;         // a pause ends a message that has no terminator
const uint8_t  BT_LINE_MAX    = 40;
const uint8_t  BT_BYTES_PER_PASS = 32;       // keeps one pass short
const int      JOY_DEADBAND   = 5;           // percent

bool     joyOn = true;
int      joyX = 0, joyY = 0;
bool     joyFresh = false;                   // phone connected
uint8_t  joyLowTicks = 0;
bool     joyEverMsg = false;                 // at least one message has arrived
static uint8_t btBadRaw[8];                  // the last rejected line, shown by joyRaw
static uint8_t btBadRawLen = 0;
uint16_t btBytes = 0, btBad = 0;             // bytes received / lines rejected (wrap at 65535), shown by joy
uint32_t lastMsgMs = 0;                      // when the last valid message arrived
float    joyStaleS = 0.0f;                   // joyStale=: seconds with no message before a held stick is stopped (0 = never)
float    joyLastL = 0.0f, joyLastR = 0.0f;   // last left / right output sent (legacy mode: both = the one speed)
bool     joyForce = true;                    // apply the next message even if unchanged
float    driveS = 0.0f;                      // spin share of the last drive calculation (for the 'drive' query)
float    pctSpin   = 0.3f;                   // speed at a full-right / full-left stick, as a fraction of rpmMax (0.1..1)
float    joyCurve  = 2.0f;                   // stick radius -> speed: speed = radius^joyCurve (1 = linear)
float    spinCurve = 1.5f;                   // forward/back -> spin blend: spin share = turn^spinCurve (1 = linear)
float    joyDead   = 5.0f;                   // dead band around the centre, percent of the radius
static char     btBuf[BT_LINE_MAX];
static uint8_t  btLen = 0;
static uint32_t btLastByteMs = 0;

static int clamp100(long v) { return v > 100 ? 100 : (v < -100 ? -100 : (int)v); }

// Exactly "JOYSTICK:<x>,<y>". Anything else is rejected and x, y are left alone.
static bool parseJoystick(const char* s, int& x, int& y) {
  static const char PREFIX[] = "JOYSTICK:";
  const size_t plen = sizeof(PREFIX) - 1;
  if (strncmp(s, PREFIX, plen) != 0) return false;
  char* p;
  const char* start = s + plen;
  long a = strtol(start, &p, 10);
  if (p == start || *p != ',') return false;
  const char* second = p + 1;
  long b = strtol(second, &p, 10);
  if (p == second || *p != '\0') return false;
  x = clamp100(a);
  y = clamp100(b);
  return true;
}

static float joyToRpm(int y) {
  int a = y < 0 ? -y : y;
  if (a <= JOY_DEADBAND) return 0.0f;
  float r = (float)(a - JOY_DEADBAND) / (float)(100 - JOY_DEADBAND) * motor[0].s.rpmMax;   // full stick = rpmMax
  return y < 0 ? -r : r;
}

static float curvePow(float v, float e) {          // v in 0..1. Squares and cubes avoid the slow powf on the AVR
  if (e == 1.0f) return v;
  if (e == 2.0f) return v * v;
  if (e == 3.0f) return v * v * v;
  return powf(v, e);
}

// Drive mode: stick (x, y, -100..100) -> left and right speed, rpm.
//   magnitude = rpmMax * radius^joyCurve                        (radius 0..1, after the dead band)
//   turn      = |x| / (|x| + |y|)   0 = straight forward/back, 0.5 = 45 degrees, 1 = sideways
//   spin      = turn^spinCurve      the share of the way toward a spin on the spot
//   left  = magnitude * ((1 - spin) * dir + spin * pctSpin * side)
//   right = magnitude * ((1 - spin) * dir - spin * pctSpin * side)       dir = sign(y), side = sign(x)
// (no sine, cosine or atan, which are slow on the AVR; the 45 degree point is exact)
static void joyDrive(int x, int y, float& L, float& R) {
  L = 0.0f; R = 0.0f; driveS = 0.0f;
  float fx = x * 0.01f, fy = y * 0.01f;
  float r = sqrtf(fx * fx + fy * fy);
  float dead = joyDead * 0.01f;
  if (r <= dead || r <= 0.0f) return;
  float rr = (r - dead) / (1.0f - dead);
  if (rr > 1.0f) rr = 1.0f;
  float ax = fabsf(fx), ay = fabsf(fy);
  float s = curvePow(ax / (ax + ay), spinCurve);
  float dir  = fy > 0.0f ? 1.0f : (fy < 0.0f ? -1.0f : 0.0f);
  float side = fx > 0.0f ? 1.0f : (fx < 0.0f ? -1.0f : 0.0f);
  float top  = motor[0].s.rpmMax * curvePow(rr, joyCurve);
  float a = (1.0f - s) * dir, b = s * pctSpin * side;
  L = top * (a + b);
  R = top * (a - b);
  driveS = s;
}

// Left motors: M1 and slave L (M3, M5). Right motors: M2 and slave R (M4, M6). Standalone: M1 = left, M2 = right.
static void applyDrive(float L, float R) {
  rpmTarget[0] = constrain(L, -motor[0].s.rpmMax, motor[0].s.rpmMax);
  rpmTarget[1] = constrain(R, -motor[1].s.rpmMax, motor[1].s.rpmMax);
#if ROLE == ROLE_MASTER
  for (uint8_t k = 0; k < NUM_SLAVES; k++) {
    remoteRpm[2 * k]     = constrain(L, -motor[0].s.rpmMax, motor[0].s.rpmMax);   // the slave clamps to its own limit too
    remoteRpm[2 * k + 1] = constrain(R, -motor[0].s.rpmMax, motor[0].s.rpmMax);
  }
#endif
}

static void joyOutput(float L, float R) {
  if (driveMode) applyDrive(L, R);
  else           applyTargets(L);                    // sel=1..6, b, a: the stick's Y sets one speed for the selected motors
}

static void joyStop() {                              // zero what the joystick set, once
  if (joyOn && (joyLastL != 0.0f || joyLastR != 0.0f)) { joyLastL = 0.0f; joyLastR = 0.0f; joyOutput(0.0f, 0.0f); }
}

// pctSpin, joyCurve, spinCurve, joyDead: set by name=value, read by typing the name.
struct JoyVar { const char* name; float* v; float lo, hi; };
const JoyVar JOYVARS[] = {
  {"pctSpin",   &pctSpin,   0.1f, 1.0f},
  {"joyCurve",  &joyCurve,  1.0f, 4.0f},
  {"spinCurve", &spinCurve, 1.0f, 4.0f},
  {"joyDead",   &joyDead,   0.0f, 30.0f},
};
const uint8_t NUM_JOYVARS = sizeof(JOYVARS) / sizeof(JOYVARS[0]);

static bool joyVarQuery(const char* name) {
  for (uint8_t k = 0; k < NUM_JOYVARS; k++) {
    if (strcmp(name, JOYVARS[k].name) == 0) { Con.print(name); Con.print(F(" = ")); Con.println(*JOYVARS[k].v, 2); return true; }
  }
  return false;
}
static bool joyVarSet(const char* name, float v) {
  for (uint8_t k = 0; k < NUM_JOYVARS; k++) {
    if (strcmp(name, JOYVARS[k].name) == 0) {
      *JOYVARS[k].v = constrain(v, JOYVARS[k].lo, JOYVARS[k].hi);
      joyForce = true;                               // the next stick message is recalculated
      return joyVarQuery(name);
    }
  }
  return false;
}

static void btLine() {
  btBuf[btLen] = '\0';
  int x, y;
  if (btLen > 0 && !parseJoystick(btBuf, x, y)) {
    btBad++;
    btBadRawLen = btLen < sizeof(btBadRaw) ? btLen : sizeof(btBadRaw);
    memcpy(btBadRaw, btBuf, btBadRawLen);
  }
  if (btLen > 0 && parseJoystick(btBuf, x, y)) {
    joyX = x; joyY = y; joyFresh = true; joyLowTicks = 0; joyEverMsg = true; lastMsgMs = millis();   // a message proves the link is up
    if (joyOn) {
      float L, R;
      if (driveMode) joyDrive(x, y, L, R);
      else           L = R = joyToRpm(y);
      if (joyForce || L != joyLastL || R != joyLastR) { joyForce = false; joyLastL = L; joyLastR = R; joyOutput(L, R); }
    }
  }
  btLen = 0;
}

// Called every 10 ms from medium slice 3. Never blocks, never prints.
static void btService() {
  for (uint8_t n = 0; n < BT_BYTES_PER_PASS && BT.available() > 0; n++) {
    int c = BT.read();
    btBytes++;
    btLastByteMs = millis();
    if (c == '\n' || c == '\r') btLine();
    else if (btLen < BT_LINE_MAX - 1) btBuf[btLen++] = (char)c;
    else btLen = 0;                                          // overlong garbage: drop it
  }
  if (btLen > 0 && (millis() - btLastByteMs) > BT_LINE_IDLE_MS) btLine();
}

// Link check, once per slow pass. Holding the stick still sends nothing, which is fine while
// STATE stays high. Phone disconnected or out of range: STATE drops and the motors are stopped.
static void btHeartbeat() {
#if BT_STATE_PIN >= 0
  if (digitalRead(BT_STATE_PIN) == HIGH) {
    joyLowTicks = 0;
    joyFresh = true;
  } else if (joyLowTicks < 255) {
    joyLowTicks++;
  }
  if (joyLowTicks >= JOY_LOST_TICKS && joyFresh) {
    joyFresh = false; joyX = 0; joyY = 0;
    joyStop();
  }
#endif
  // Optional: a half-open Bluetooth link can leave STATE high with nobody there. If joyStale > 0,
  // a stick held away from centre with no message for that long is stopped. Off by default,
  // because the app sends nothing while the stick is held still.
  if (joyStaleS > 0.0f && joyOn && (joyLastL != 0.0f || joyLastR != 0.0f) && (millis() - lastMsgMs) > (uint32_t)(joyStaleS * 1000.0f)) {
    joyX = 0; joyY = 0; joyStop();
  }
}
#endif

static void runMotor(uint8_t i) {
  if (faultLatched) return;
  if (iBurst > 1) {                                   // average a burst of readings, then run this motor's step straight away
    uint32_t sum = 0;
    for (uint8_t n = 0; n < iBurst; n++) sum += (i == 0) ? md.getM1CurrentMilliamps() : md.getM2CurrentMilliamps();
    motor[i].setBurstAmps((float)sum / ((float)iBurst * 1000.0f), MEDIUM_S);
  }
  motor[i].setTarget(run ? rpmTarget[i] : 0.0f);
  motor[i].step(MEDIUM_S);
  driveMotor(i, motor[i].cmd());
}

// Medium task, four slices 2.5 ms apart. Each motor still runs every 10 ms.
void mediumTask(uint8_t slice) {
  switch (slice) {
    case 0:
#if ROLE != ROLE_STANDALONE
      linkService();
#endif
      break;
    case 1: runMotor(0); break;
    case 2: runMotor(1); break;
    case 3:
#if ROLE != ROLE_SLAVE
      btService();
#endif
      // Print or read a command only when a whole line fits in the TX buffer
      // (empty = 63 free bytes), so a print can never block this slice.
      if (Con.availableForWrite() < TX_ROOM) break;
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
      Con.print(F("I1:"));  Con.print(I1, 3);  break;
    case 1: Con.print(F(",I2:")); Con.print(I2, 3); break;
    case 2: Con.print(F(",r1:")); Con.print(r1, 1); break;
    case 3: Con.print(F(",r2:")); Con.print(r2, 1); break;
    case 4: Con.print(F(",c1:")); Con.print(c1);    break;
    case 5: Con.print(F(",c2:")); Con.print(c2);    break;
    case 6: Con.print(F(",f1:")); Con.print(f1, 2); break;   // fast current
    case 7: Con.print(F(",f2:")); Con.println(f2, 2); plotBusy = false; break;
  }
}

static void pidPlotSlice(uint8_t slice) {
  // rc = speed command after the ramp (rpm), r = rpm estimate, e = error, c = output command (counts),
  // p i d = PID terms in counts, f = feedforward in counts. e p i d are multiplied by pscale.
  static float v[8];
  const float k = (float)motor[psel - 1].s.maxOut;
  switch (slice) {
    case 0: {
      const MotorChannel& m = motor[psel - 1];
      v[0] = m.rpmCmd();                v[1] = m.rpmEst();
      v[2] = (m.rpmCmd() - m.rpmEst()) * pscale;
      v[3] = (float)m.cmd();
      v[4] = m.pidP() * k * pscale;     v[5] = m.pidI() * k * pscale;     v[6] = m.pidD() * k * pscale;
      v[7] = m.ffTerm() * k;
      Con.print(F("rc:")); Con.print(v[0], 1); break;
    }
    case 1: Con.print(F(",r:")); Con.print(v[1], 1); break;
    case 2: Con.print(F(",e:")); Con.print(v[2], 2); break;
    case 3: Con.print(F(",c:")); Con.print(v[3], 0); break;
    case 4: Con.print(F(",p:")); Con.print(v[4], 2); break;
    case 5: Con.print(F(",i:")); Con.print(v[5], 2); break;
    case 6: Con.print(F(",d:")); Con.print(v[6], 2); break;
    case 7: Con.print(F(",f:")); Con.println(v[7], 1); plotBusy = false; break;
  }
}

#if ROLE == ROLE_MASTER
static void printRemoteFault() {
  Con.print(F("FAULT"));
  for (uint8_t k = 0; k < NUM_SLAVES; k++) if (remoteFault & (1 << k))       { Con.print(F(" S")); Con.print(k + 1); }
  for (uint8_t k = 0; k < NUM_SLAVES; k++) if (remoteFault & (4 << k))       { Con.print(F(" LINK S")); Con.print(k + 1); }
  Con.println(F(" - send r to clear"));
}
#endif

#if CONSOLE_BT && CONSOLE_STATE_PIN >= 0
// Console HC-05 link check, once per slow pass. The laptop is the operator: if its Bluetooth link
// drops (STATE low for 0.3 s after it had been up) every target goes to 0. run stays on.
static const uint8_t CONSOLE_LOST_TICKS = 3;
static uint8_t conLowTicks = 0;
static bool    conWasUp = false;      // link has come up at least once and is still believed up
static bool    conLostMsg = false;    // message waiting for TX room
static void consoleHeartbeat() {
  if (digitalRead(CONSOLE_STATE_PIN) == HIGH) {
    conLowTicks = 0;
    conWasUp = true;
  } else if (conLowTicks < 255) {
    conLowTicks++;
  }
  if (conLowTicks >= CONSOLE_LOST_TICKS && conWasUp) {
    conWasUp = false;
    for (uint8_t i = 0; i < NUM_MOTORS; i++) rpmTarget[i] = 0.0f;
#if ROLE == ROLE_MASTER
    for (uint8_t k = 0; k < 2 * NUM_SLAVES; k++) remoteRpm[k] = 0.0f;
#endif
    joyLastL = 0.0f; joyLastR = 0.0f; joyForce = true;
    conLostMsg = true;
  }
  if (conLostMsg && Serial.availableForWrite() >= TX_ROOM) {   // the message goes to USB only (the console is gone)
    conLostMsg = false;
    Serial.println(F("CONSOLE LOST - all targets set to 0 (run stays on)"));
  }
}
#endif


// One line per slow pass (3 lines), 100 ms apart.
static void printFaultInfo() {
  switch (faultInfoStep) {
    case 1:
      if (fsnap.f1 || fsnap.f2) {
        Con.print(F("cause: DRIVER FLT"));
        if (fsnap.f1) Con.print(F(" M1"));
        if (fsnap.f2) Con.print(F(" M2"));
        Con.print(F(" low ")); Con.print(fsnap.lowMs); Con.println(F(" ms"));
      } else {
        Con.print(F("cause: SOFTWARE TRIP (fast current > trip)"));
        if (fsnap.o1) Con.print(F(" M1"));
        if (fsnap.o2) Con.print(F(" M2"));
        Con.println();
      }
      break;
    case 2:
      Con.print(F("If ")); Con.print(fsnap.fast[0], 1); Con.print(F(" ")); Con.print(fsnap.fast[1], 1);
      Con.print(F(" | Iavg ")); Con.print(fsnap.avg[0], 1); Con.print(F(" ")); Con.print(fsnap.avg[1], 1);
      Con.print(F(" | raw pk ")); Con.print(fsnap.pk[0], 1); Con.print(F(" ")); Con.println(fsnap.pk[1], 1);
      break;
    default:
      Con.print(F("cmd ")); Con.print(fsnap.cmd[0]); Con.print(F(" ")); Con.print(fsnap.cmd[1]);
      Con.print(F(" | lim ")); Con.print(fsnap.lim[0], 2); Con.print(F(" ")); Con.print(fsnap.lim[1], 2);
      Con.print(F(" | Ilim ")); Con.print(fsnap.limA[0], 1); Con.print(F(" ")); Con.println(fsnap.limA[1], 1);
      break;
  }
  faultInfoStep = (faultInfoStep >= 3) ? 0 : faultInfoStep + 1;
}

// Slow task: 100 ms period, 10 slices. Slice 0 does housekeeping and starts a plot line.
void slowTask(uint8_t slice) {
#if ROLE != ROLE_SLAVE
  if (slice == 3) btHeartbeat();
#endif
#if CONSOLE_BT && CONSOLE_STATE_PIN >= 0
  if (slice == 3) consoleHeartbeat();
#endif
  if (slice == 0) {
    if (statsResetPending) {           // after a 't' has finished printing
      sched.resetStats();
      statsResetPending = false;
    }
    if (faultInfoStep && (faultLineSeen || !faultLatched) && Con.availableForWrite() >= TX_ROOM) { printFaultInfo(); return; }
    if (faultLatched) {                // the FAULT line is printed once per fault (the fault command repeats the report)
      if (!faultLineSeen && Con.availableForWrite() >= TX_ROOM) {
        faultLineSeen = true;
        Con.print(F("FAULT"));
        if (faultOC) Con.print(F(" OVERCURRENT"));
        if (faultM1) Con.print(F(" M1"));
        if (faultM2) Con.print(F(" M2"));
        Con.println(F(" - send r to clear"));
      }
      return;                           // no plot lines while faulted
    }
#if ROLE == ROLE_MASTER
    if (remoteFault) return;                       // reported once, in slice 1; no plot lines while faulted
    if (remoteClearedMsg) { remoteClearedMsg = false; Con.println(F("remote fault cleared. <enter> to run")); return; }
    if (autoRunMsg) { autoRunMsg = false; Con.println(F("all slaves answering: run = 1 (auto-start)")); return; }
#endif
    plotBusy = plotOn && printJob == JOB_NONE;
  }
#if ROLE == ROLE_MASTER
  {                                                                    // remote fault line: once per change, 10 ms after a local one
    static uint8_t remoteShown = 0;
    if (!remoteFault) remoteShown = 0;
    else if (slice == 1 && remoteFault != remoteShown && Con.availableForWrite() >= TX_ROOM) { remoteShown = remoteFault; printRemoteFault(); }
  }
  if (slice == 2 && clearFailedMsg) { clearFailedMsg = false; Con.println(F("remote fault still present")); }
#endif
  if (plotBusy) { if (psel) pidPlotSlice(slice); else plotSlice(slice); }
}

// ------------------------------------------------------------------ commands
struct Var {
  const char* name;
  float MotorSettings::*field;
  float lo;
  float hi;
};

const Var VARS[] = {
  {"Kp",      &MotorSettings::Kp,               0.0f,     100.0f},
  {"Ki",      &MotorSettings::Ki,               0.0f,     100.0f},
  {"Kd",      &MotorSettings::Kd,               0.0f,     100.0f},
  {"iForget", &MotorSettings::iForget,          0.0f,     1.0f},
  {"pidRate", &MotorSettings::pidRateLim,       0.00001f, 10.0f},
  {"Ke",      &MotorSettings::Ke,               0.01f,    1.0f},
  {"R",       &MotorSettings::R,                0.01f,    20.0f},
  {"Vo",      &MotorSettings::V0,               0.0f,     3.0f},
  {"riSlew",  &MotorSettings::riSlewPerSec,     0.1f,     100.0f},    // R*I release / re-engage rate, per second
  {"ffRI",    &MotorSettings::ffRI,             0.0f,     2.0f},      // feedforward share of R*I
  {"tau",     &MotorSettings::currentTauS,      0.001f,   60.0f},
  {"rampInc", &MotorSettings::rampIncCountsPerSec, 1.0f,  4000.0f},     // away from zero
  {"rampDec", &MotorSettings::rampDecCountsPerSec, 1.0f,  4000.0f},     // toward zero
  {"rpmRampInc", &MotorSettings::rpmRampIncPerSec, 1.0f,   100000.0f},   // away from zero
  {"rpmRampDec", &MotorSettings::rpmRampDecPerSec, 1.0f,   100000.0f},   // toward zero
  {"limitA",      &MotorSettings::currentLimitA, 0.1f,     40.0f},     // amps (also the test torque limit)
  {"limitAGain",  &MotorSettings::limGain,       0.01f,    5.0f},
  {"limitV",      &MotorSettings::limitV,        0.1f,     60.0f},    // volts: output voltage cap
  {"iTau",    &MotorSettings::ampsFastTauS,     0.002f,   1.0f},      // fast current filter, seconds
  {"trip",    &MotorSettings::tripAmps,         1.0f,     100.0f},     // amps
  {"tripT",   &MotorSettings::tripTimeS,        0.01f,    10.0f},     // seconds
};
const uint8_t NUM_VARS = sizeof(VARS) / sizeof(VARS[0]);

static void printSel() {
#if ROLE == ROLE_MASTER
  if (driveMode) { Con.print(F("d (drive: L=M1,3,5 R=M2,4,6)")); return; }
#else
  if (driveMode) { Con.print(F("d (drive: L=M1 R=M2)")); return; }
#endif
  if (sel == SEL_ALL && NUM_SEL > NUM_MOTORS) { Con.print(F("all")); return; }
  bool first = true;
  for (uint8_t i = 0; i < NUM_SEL; i++) {
    if (sel & (1 << i)) {
      if (!first) Con.print('+');
      Con.print(i + 1);
      first = false;
    }
  }
}

// Sets the speed target of every selected motor, no printing (the joystick uses this too).
static void applyTargets(float rpm) {
  for (uint8_t i = 0; i < NUM_MOTORS; i++) {
    if (sel & (1 << i)) {
      rpmTarget[i] = constrain(rpm, -motor[i].s.rpmMax, motor[i].s.rpmMax);
    }
  }
#if ROLE == ROLE_MASTER
  for (uint8_t i = 0; i < 2 * NUM_SLAVES; i++) {
    if (sel & (1 << (NUM_MOTORS + i))) {
      remoteRpm[i] = constrain(rpm, -motor[0].s.rpmMax, motor[0].s.rpmMax);   // the slave clamps to its own limit too
    }
  }
#endif
}

static void setTargets(float rpm) {
#if ROLE == ROLE_SLAVE
  Con.println(F("slave: speed comes from the master"));
  return;
#endif
  applyTargets(rpm);
  Con.print(F("rpm target = ")); Con.print(rpm, 1);
  Con.print(F(" on motor ")); printSel(); Con.println();
}

// A name typed on its own ("Kp", "limitA", "rpm", "sel") prints the current value for
// both motors. Returns false if the name is not known. One line, under 58 bytes.
static bool queryVariable(const char* name) {
  if (strcmp(name, "rpmRamp") == 0) {                    // one line: M1 and M2, Inc then Dec
    Con.print(F("rpmRamp inc ")); Con.print(motor[0].s.rpmRampIncPerSec, 0); Con.print(F("/")); Con.print(motor[1].s.rpmRampIncPerSec, 0);
    Con.print(F(" dec ")); Con.print(motor[0].s.rpmRampDecPerSec, 0); Con.print(F("/")); Con.println(motor[1].s.rpmRampDecPerSec, 0);
    return true;
  }
  if (strcmp(name, "ramp") == 0) {                    // one line: M1 and M2, Inc then Dec
    Con.print(F("ramp inc ")); Con.print(motor[0].s.rampIncCountsPerSec, 0); Con.print(F("/")); Con.print(motor[1].s.rampIncCountsPerSec, 0);
    Con.print(F(" dec ")); Con.print(motor[0].s.rampDecCountsPerSec, 0); Con.print(F("/")); Con.println(motor[1].s.rampDecCountsPerSec, 0);
    return true;
  }
  if (strcmp(name, "fault") == 0) {
    if (fsnap.valid) faultInfoStep = 1; else Con.println(F("no fault recorded"));
    return true;
  }
  if (strcmp(name, "faultMs") == 0) {
    Con.print(F("faultMs = ")); Con.println(faultMs, 0);
    return true;
  }
  if (strcmp(name, "iBurst") == 0) {
    Con.print(F("iBurst = ")); Con.println(iBurst);
    return true;
  }
  if (strcmp(name, "psel") == 0) {
    Con.print(F("psel = ")); Con.println(psel);
    return true;
  }
  if (strcmp(name, "pscale") == 0) {
    Con.print(F("pscale = ")); Con.println(pscale, 3);
    return true;
  }
  if (strcmp(name, "sel") == 0) {
    Con.print(F("motor selection = ")); printSel(); Con.println();
    return true;
  }
#if ROLE == ROLE_MASTER
  if (strcmp(name, "rpm") == 0) {
    Con.print(F("rpm M1-6:"));
    for (uint8_t i = 0; i < NUM_MOTORS; i++)     { Con.print(F(" ")); Con.print(rpmTarget[i], 1); }
    for (uint8_t i = 0; i < 2 * NUM_SLAVES; i++) { Con.print(F(" ")); Con.print(remoteRpm[i], 1); }
    Con.println();
    return true;
  }
  if (strcmp(name, "totalA") == 0) {
    Con.print(F("totalA = ")); Con.println(totalA, 1);
    return true;
  }
#else
  if (strcmp(name, "rpm") == 0) {
    Con.print(F("rpm target: M1=")); Con.print(rpmTarget[0], 1);
    Con.print(F(" M2="));            Con.println(rpmTarget[1], 1);
    return true;
  }
#endif
#if ROLE != ROLE_SLAVE
  if (strcmp(name, "joy") == 0) {
    Con.print(F("joy ")); Con.print(joyOn ? F("on") : F("off"));
    Con.print(joyFresh ? F(" bt=connected Y=") : F(" bt=NOT connected Y=")); Con.print(joyY);
    if (joyEverMsg) { Con.print(F(" msg ")); Con.print((millis() - lastMsgMs) / 1000.0f, 1); Con.print('s'); }
    else Con.print(F(" no msg yet"));
    Con.print(F(" rx=")); Con.print(btBytes); Con.print(F(" bad=")); Con.println(btBad);
    return true;
  }
  if (strcmp(name, "joyRaw") == 0) {              // the last rejected line, as hex then as text
    if (btBadRawLen == 0) { Con.println(F("joyRaw: nothing rejected yet")); return true; }
    Con.print(F("bad:"));
    for (uint8_t i = 0; i < btBadRawLen; i++) {
      Con.print(F(" "));
      Con.print("0123456789ABCDEF"[btBadRaw[i] >> 4]);
      Con.print("0123456789ABCDEF"[btBadRaw[i] & 15]);
    }
    Con.print(F(" \""));
    for (uint8_t i = 0; i < btBadRawLen; i++) Con.print((btBadRaw[i] >= 32 && btBadRaw[i] < 127) ? (char)btBadRaw[i] : '.');
    Con.println(F("\""));
    return true;
  }
  if (joyVarQuery(name)) return true;
  if (strcmp(name, "drive") == 0) {
    Con.print(F("drive ")); Con.print(driveMode ? F("on") : F("off"));
    Con.print(F(" L=")); Con.print(joyLastL, 1); Con.print(F(" R=")); Con.print(joyLastR, 1);
    Con.print(F(" X=")); Con.print(joyX); Con.print(F(" Y=")); Con.print(joyY);
    Con.print(F(" spin=")); Con.println(driveS, 2);
    return true;
  }
  if (strcmp(name, "joyStale") == 0) {
    Con.print(F("joyStale = ")); Con.print(joyStaleS, 1); Con.println(F(" s (0 = off)"));
    return true;
  }
#endif
  for (uint8_t k = 0; k < NUM_VARS; k++) {
    if (strcmp(name, VARS[k].name) == 0) {
      Con.print(name); Con.print(F(": M1=")); Con.print(motor[0].s.*(VARS[k].field), 5);
      Con.print(F(" M2="));                      Con.println(motor[1].s.*(VARS[k].field), 5);
      return true;
    }
  }
  return false;
}

static void setVariable(const char* name, float v) {
  if (strcmp(name, "rpmRamp") == 0) {                    // both directions at once, one reply line
    if ((sel & ((1 << NUM_MOTORS) - 1)) == 0) { Con.println(F("settings: type them on that board's USB")); return; }
    float val = constrain(v, 1.0f, 100000.0f);
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
      if (sel & (1 << i)) { motor[i].s.rpmRampIncPerSec = val; motor[i].s.rpmRampDecPerSec = val; motor[i].applySettings(); }
    }
    Con.print(F("rpmRamp (inc+dec) = ")); Con.print(val, 1);
    Con.print(F(" on motor ")); printSel(); Con.println();
    return;
  }
  if (strcmp(name, "ramp") == 0) {                    // both directions at once, one reply line
    if ((sel & ((1 << NUM_MOTORS) - 1)) == 0) { Con.println(F("settings: type them on that board's USB")); return; }
    float val = constrain(v, 1.0f, 100000.0f);
    for (uint8_t i = 0; i < NUM_MOTORS; i++) {
      if (sel & (1 << i)) { motor[i].s.rampIncCountsPerSec = val; motor[i].s.rampDecCountsPerSec = val; motor[i].applySettings(); }
    }
    Con.print(F("ramp (inc+dec) = ")); Con.print(val, 1);
    Con.print(F(" on motor ")); printSel(); Con.println();
    return;
  }
  for (uint8_t k = 0; k < NUM_VARS; k++) {
    if (strcmp(name, VARS[k].name) == 0) {
      if ((sel & ((1 << NUM_MOTORS) - 1)) == 0) {          // only slave motors selected
        Con.println(F("settings: type them on that board's USB"));
        return;
      }
      float val = constrain(v, VARS[k].lo, VARS[k].hi);
      for (uint8_t i = 0; i < NUM_MOTORS; i++) {
        if (sel & (1 << i)) {
          motor[i].s.*(VARS[k].field) = val;
          motor[i].applySettings();
        }
      }
      Con.print(name); Con.print(F(" = ")); Con.print(val, 5);
      Con.print(F(" on motor ")); printSel(); Con.println();
      return;
    }
  }
  Con.println(F("Unknown variable"));
}

// Each *Line() function prints ONE line shorter than 64 bytes and returns true,
// or returns false when there are no more lines.
static bool measureLine(uint8_t i) {
#if ROLE == ROLE_MASTER
  if (i >= 2 * NUM_MOTORS) {                 // links and budgets
    uint8_t k = i - 2 * NUM_MOTORS;
    if (k < NUM_SLAVES) {
      Con.print(F("S")); Con.print(k + 1);
      Con.print(slaveLink[k].linkOk() ? F(" link=ok") : F(" link=DOWN"));
      Con.print(F(" IL=")); Con.print(slaveAmps[2 * k], 2);
      Con.print(F(" IR=")); Con.print(slaveAmps[2 * k + 1], 2);
      Con.print(F(" fl=")); Con.println((int)slaveFlags[k]);
      return true;
    }
    if (k == NUM_SLAVES) {
      Con.print(F("budget:"));
      for (uint8_t j = 0; j < NUM_SEL; j++) { Con.print(F(" ")); Con.print(lastBudget[j], 1); }
      Con.println();
      return true;
    }
    return false;
  }
#else
  if (i >= 2 * NUM_MOTORS) return false;
#endif
  if (i >= NUM_MOTORS) {                     // second pair of lines: current limiting
    uint8_t k = i - NUM_MOTORS;
    Con.print(F("M")); Con.print(k + 1);
    Con.print(F(" If=")); Con.print(motor[k].ampsFast(), 2);
    Con.print(F(" lim=")); Con.print(motor[k].limitFrac(), 2);
    Con.print(F(" Ilim=")); Con.print(motor[k].limitA(), 1);
    Con.print(F(" trip=")); Con.println(motor[k].tripTimer(), 2);
    return true;
  }
  Con.print(F("M")); Con.print(i + 1);
  Con.print(F(" t=")); Con.print(rpmTarget[i], 1);
  Con.print(F(" c=")); Con.print(motor[i].rpmCmd(), 1);
  Con.print(F(" e=")); Con.print(motor[i].rpmEst(), 1);
  Con.print(F(" I=")); Con.print(motor[i].amps(), 3);
  Con.print(F(" pid=")); Con.print(motor[i].pidOut(), 3);
  Con.print(F(" out=")); Con.println(motor[i].cmd());
  return true;
}

// Task timing in microseconds since the last 't': worst start lateness, worst run time, overruns.
static bool timingLine(uint8_t i) {
  static const char* const names[3] = {"fast  ", "medium", "slow  "};
  if (i >= 3) return false;
  int8_t id = (i == 0) ? idFast : (i == 1) ? idMedium : idSlow;
  Con.print(names[i]);
  Con.print(F(": late ")); Con.print(sched.maxLateUs(id));
  Con.print(F(" run ")); Con.print(sched.maxRunUs(id));
  Con.print(F(" over ")); Con.println(sched.overrunCount(id));
  return true;
}

#undef JOY_HELP_BASE
#if ROLE == ROLE_MASTER
#define JOY_HELP_BASE 14             // the master has two more help lines before the joystick ones
#else
#define JOY_HELP_BASE 12
#endif
static bool helpLine(uint8_t i) {
  switch (i) {
    case 0:  Con.println(F("<enter> run/stop | sel=1|2|b | 75 or rpm=75")); return true;
    case 1:  Con.println(F("PID (per ms): Kp= Ki= Kd= iForget= pidRate=")); return true;
    case 2:  Con.println(F("model: Ke= R= Vo= | ffRI= (R*I share) riSlew= (/s)")); return true;
    case 3:  Con.println(F("tau= slow current filter, s (rpm estimate, R*I)")); return true;
    case 4:  Con.println(F("iBurst= 1..32 current burst average (1 = off)")); return true;
    case 5:  Con.println(F("ramps /s: rampInc= rampDec= (counts) ramp= both")); return true;
    case 6:  Con.println(F("rpm ramps /s: rpmRampInc= rpmRampDec= rpmRamp= both")); return true;
    case 7:  Con.println(F("limits: limitA= limitAGain= iTau= limitV= (A, V)")); return true;
    case 8:  Con.println(F("trip= tripT= (A, s) | faultMs= (ms, 0 = off)")); return true;
    case 9:  Con.println(F("p plot | psel=0|1|2 type | pscale= scales e p i d")); return true;
    case 10: Con.println(F("m measure | t timing (us) | r clear | fault cause")); return true;
    case 11: Con.println(F("a name alone (Kp, limitA, rpm, sel...) shows its value")); return true;
#if ROLE == ROLE_MASTER
    case 12: Con.println(F("MASTER: sel=1..6|b|a (3-6 = slave motors)")); return true;
    case 13: Con.println(F("totalA= total current budget, amps (0 = off)")); return true;
#endif
#if ROLE != ROLE_SLAVE
    case JOY_HELP_BASE + 0: Con.println(F("joy=1|0 HC-05 joystick on/off (joy shows its state)")); return true;
    case JOY_HELP_BASE + 1: Con.println(F("joyStale= s, stop a held stick after s without msgs")); return true;
#if ROLE == ROLE_MASTER
    case JOY_HELP_BASE + 2: Con.println(F("sel=d joystick drive: L=M1,3,5 R=M2,4,6 (drive)")); return true;
#else
    case JOY_HELP_BASE + 2: Con.println(F("sel=d joystick drive: L=M1 R=M2 (drive shows)")); return true;
#endif
    case JOY_HELP_BASE + 3: Con.println(F("pctSpin= joyCurve= spinCurve= joyDead= (percent)")); return true;
#endif
#if ROLE == ROLE_SLAVE
    case 12: Con.println(F("SLAVE: run and speed come from the master")); return true;
#endif
  }
  return false;
}

// ---- 'h': a snapshot of every setting and its value, in the form you can type back (Kp=0.003 ...) ----
// Numbers print with only the digits they need. Values are M1's; a setting whose M2 value is different
// is listed again afterwards as "M2 name=value". Every line stays under 58 bytes.
static void printNum(float v) {
  if (v < 0) { Con.print('-'); v = -v; }
  uint8_t dec = (v >= 100.0f) ? 0 : (v >= 10.0f) ? 1 : (v >= 1.0f) ? 2 : (v >= 0.1f) ? 3 : (v >= 0.01f) ? 4 : 6;
  long scale = 1;
  for (uint8_t d = 0; d < dec; d++) scale *= 10;
  long n = (long)(v * (float)scale + 0.5f);
  Con.print(n / scale);
  long f = n % scale;
  if (f != 0) {
    Con.print('.');
    uint8_t digits = dec;
    while (f % 10 == 0) { f /= 10; digits--; }           // drop trailing zeros
    char buf[8]; uint8_t k = digits;
    buf[k] = '\0';
    while (k > 0) { buf[--k] = '0' + (f % 10); f /= 10; }
    Con.print(buf);
  }
}

static bool settingValue(const char* name, uint8_t m, float& v) {
  for (uint8_t k = 0; k < NUM_VARS; k++) {
    if (strcmp(name, VARS[k].name) == 0) { v = motor[m].s.*(VARS[k].field); return true; }
  }
  if (strcmp(name, "faultMs") == 0) { v = faultMs; return true; }
  if (strcmp(name, "iBurst") == 0)  { v = iBurst;  return true; }
  if (strcmp(name, "psel") == 0)    { v = psel;    return true; }
  if (strcmp(name, "pscale") == 0)  { v = pscale;  return true; }
#if ROLE != ROLE_SLAVE
  for (uint8_t k = 0; k < NUM_JOYVARS; k++) {
    if (strcmp(name, JOYVARS[k].name) == 0) { v = *JOYVARS[k].v; return true; }
  }
  if (strcmp(name, "joyStale") == 0) { v = joyStaleS; return true; }
  if (strcmp(name, "joy") == 0)      { v = joyOn ? 1.0f : 0.0f; return true; }
#endif
#if ROLE == ROLE_MASTER
  if (strcmp(name, "totalA") == 0)   { v = totalA; return true; }
#endif
  return false;
}

static const char* const VL_PID[]   = {"Kp", "Ki", "Kd", "iForget"};
static const char* const VL_MODEL[] = {"pidRate", "Ke", "R", "Vo"};
static const char* const VL_FF[]    = {"ffRI", "riSlew", "tau", "iBurst"};
static const char* const VL_RAMP[]  = {"rampInc", "rampDec", "rpmRampInc", "rpmRampDec"};
static const char* const VL_LIM[]   = {"limitA", "limitAGain", "iTau", "limitV"};
static const char* const VL_TRIP[]  = {"trip", "tripT", "faultMs"};
static const char* const VL_PLOT[]  = {"psel", "pscale"};
#if ROLE != ROLE_SLAVE
static const char* const VL_JOY[]   = {"pctSpin", "joyCurve", "spinCurve", "joyDead"};
static const char* const VL_JOY2[]  = {"joy", "joyStale"};
#endif
#if ROLE == ROLE_MASTER
static const char* const VL_TOT[]   = {"totalA"};
#endif
struct VLine { const char* const* names; uint8_t n; };
#define VL(a) {a, (uint8_t)(sizeof(a) / sizeof(a[0]))}
static const VLine VLINES[] = {
  VL(VL_PID), VL(VL_MODEL), VL(VL_FF), VL(VL_RAMP), VL(VL_LIM), VL(VL_TRIP), VL(VL_PLOT),
#if ROLE != ROLE_SLAVE
  VL(VL_JOY), VL(VL_JOY2),
#endif
#if ROLE == ROLE_MASTER
  VL(VL_TOT),
#endif
};
const uint8_t NUM_VLINES = sizeof(VLINES) / sizeof(VLINES[0]);

static bool valuesLine(uint8_t i) {
  if (i == 0) {
    Con.println(F("settings (M1; M2 listed after if different):"));
    return true;
  }
  i--;
  if (i == 0) {                                          // selection and run state
    Con.print(F("sel=")); printSel(); Con.print(F(" run=")); Con.println(run ? 1 : 0);
    return true;
  }
  i--;
  if (i < NUM_VLINES) {
    for (uint8_t k = 0; k < VLINES[i].n; k++) {
      float v = 0.0f;
      if (!settingValue(VLINES[i].names[k], 0, v)) continue;
      if (k > 0) Con.print(' ');
      Con.print(VLINES[i].names[k]); Con.print('='); printNum(v);
    }
    Con.println();
    return true;
  }
  i -= NUM_VLINES;
  uint8_t found = 0;
  for (uint8_t k = 0; k < NUM_VARS; k++) {                // settings where M2 differs from M1
    float a = motor[0].s.*(VARS[k].field), b = motor[1].s.*(VARS[k].field);
    if (a == b) continue;
    if (found == i) {
      Con.print(F("M2 ")); Con.print(VARS[k].name); Con.print('='); printNum(b); Con.println();
      return true;
    }
    found++;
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
    case JOB_VALUES:  printed = valuesLine(printIdx);  break;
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
#if ROLE == ROLE_SLAVE
    Con.println(F("slave: run comes from the master"));
    return;
#endif
    if (faultLatched) { Con.println(F("fault latched, send r")); return; }
#if ROLE == ROLE_MASTER
    runPending = false;                                    // typing <enter> always cancels a waiting auto-start
    if (remoteFault) { Con.println(F("fault latched, send r")); return; }
    if (!run) {                                            // starting: every slave must be answering
      for (uint8_t k = 0; k < NUM_SLAVES; k++) {
        if (!slaveHealthy(k)) { Con.print(F("no link to slave ")); Con.println(k + 1); return; }
      }
    }
#endif
    run = !run;
    if (run) rawPk[0] = rawPk[1] = 0.0f;                  // peak readings count from the start
    Con.print(F("run = ")); Con.println(run);
  } else if (strcmp(cmd, "m") == 0) {
    startJob(JOB_MEASURE);
  } else if (strcmp(cmd, "p") == 0) {
    plotOn = !plotOn;
    Con.println(plotOn ? F("Plot on") : F("Plot off"));
  } else if (strcmp(cmd, "t") == 0) {
    startJob(JOB_TIMING);
  } else if (strcmp(cmd, "r") == 0) {
#if ROLE == ROLE_MASTER
    if (remoteFault) { clearReq = 10; clearTries = 100; }   // asks the slaves, waits up to 1 s for them
    if (faultLatched || !remoteFault) clearFault();
#else
    clearFault();
#endif
  } else if (strcmp(cmd, "h") == 0) {
    startJob(JOB_VALUES);                                  // every setting with its value
  } else if (strcmp(cmd, "?") == 0) {
    startJob(JOB_HELP);                                    // the command list
  } else if (isNumber(cmd)) {
    setTargets(atof(cmd));
  } else {
    char* eq = strchr(cmd, '=');
    if (!eq) {                                            // a name alone: show its value
      if (!queryVariable(cmd)) Con.println(F("Unknown command, ? lists commands, h shows settings"));
      return;
    }
    *eq = '\0';
    const char* name = cmd;
    const char* val = eq + 1;
    if (strcmp(name, "sel") == 0) {
      bool wantDrive = false;
      if (*val >= '1' && *val < (char)('1' + NUM_SEL) && val[1] == '\0') sel = (uint8_t)(1 << (*val - '1'));
      else if (*val == 'b' && val[1] == '\0') sel = 0x03;
      else if (*val == 'a' && val[1] == '\0') sel = SEL_ALL;
#if ROLE != ROLE_SLAVE
      else if (*val == 'd' && val[1] == '\0') { sel = SEL_ALL; wantDrive = true; }    // joystick drive mode; typed rpm goes to all
#endif
      else {
#if ROLE == ROLE_MASTER
        Con.println(F("sel=1..6, b (1+2), a (all) or d (drive)"));
#elif ROLE == ROLE_STANDALONE
        Con.println(F("sel=1, 2, b (both), a (all) or d (drive)"));
#else
        Con.println(F("sel=1, sel=2 or sel=b"));
#endif
        return;
      }
      driveMode = wantDrive;
#if ROLE != ROLE_SLAVE
      joyForce = true;                       // the next stick message is applied in the new mode
#endif
      Con.print(F("motor selection = ")); printSel(); Con.println();
#if ROLE == ROLE_MASTER
    } else if (strcmp(name, "totalA") == 0) {
      totalA = constrain((float)atof(val), 0.0f, 500.0f);
      Con.print(F("totalA = ")); Con.println(totalA, 1);
#endif
#if ROLE != ROLE_SLAVE
    } else if (strcmp(name, "joy") == 0) {
      joyOn = (atof(val) != 0.0);
      joyForce = true;                      // the next joystick message is applied
      Con.println(joyOn ? F("joystick on") : F("joystick off"));
    } else if (strcmp(name, "joyStale") == 0) {
      joyStaleS = constrain((float)atof(val), 0.0f, 3600.0f);
      Con.print(F("joyStale = ")); Con.print(joyStaleS, 1); Con.println(F(" s (0 = off)"));
    } else if (joyVarSet(name, (float)atof(val))) {
      // pctSpin, joyCurve, spinCurve or joyDead: the reply was printed
#endif
    } else if (strcmp(name, "faultMs") == 0) {
      faultMs = constrain((float)atof(val), 0.0f, 500.0f);
      Con.print(F("faultMs = ")); Con.println(faultMs, 0);
    } else if (strcmp(name, "iBurst") == 0) {
      iBurst = (uint8_t)constrain((int)atof(val), 1, (int)IBURST_MAX);
      applyBurstMode();
      Con.print(F("iBurst = ")); Con.print(iBurst); Con.println(iBurst > 1 ? F(" (burst on)") : F(" (off)"));
    } else if (strcmp(name, "psel") == 0) {
      psel = (uint8_t)constrain((int)atof(val), 0, 2);
      Con.print(F("psel = ")); Con.println(psel);
    } else if (strcmp(name, "pscale") == 0) {
      pscale = constrain((float)atof(val), 0.001f, 1000.0f);
      Con.print(F("pscale = ")); Con.println(pscale, 3);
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
// One line buffer per port. Returns true when it handled a command.
static bool readPort(Stream& port, char* buf, uint8_t& n, uint8_t cap) {
  while (port.available() > 0) {
    char c = (char)port.read();
    if (c == '\r') continue;
    if (c == '\n') {
      buf[n] = '\0';
      n = 0;
      handleCommand(buf);
      return true;                            // the rest waits for the next pass (10 ms)
    } else if (n < cap - 1) {
      buf[n++] = c;
    } else {
      n = 0;                                  // too long: drop it
    }
  }
  return false;
}

static void readSerial() {
  static char bufU[40];
  static uint8_t nU = 0;
#if CONSOLE_BT
  static char bufC[40];
  static uint8_t nC = 0;
  static bool conFirst = false;               // alternate which port goes first, so neither can starve the other
  conFirst = !conFirst;
  if (conFirst) { if (readPort(Serial1, bufC, nC, sizeof bufC)) return; }
#endif
  if (readPort(Serial, bufU, nU, sizeof bufU)) return;
#if CONSOLE_BT
  if (!conFirst) readPort(Serial1, bufC, nC, sizeof bufC);
#endif
}

// ------------------------------------------------------------------ setup / loop
void setup() {
  Serial.begin(115200);
#if CONSOLE_BT
  Serial1.begin(115200);                                // console HC-05 (set to 115200 baud with AT+UART=115200,0,0)
#if CONSOLE_STATE_PIN >= 0
  pinMode(CONSOLE_STATE_PIN, INPUT);
#endif
#endif
  delay(2000);   // give time for the serial monitor to start

  Con.println(F("SETUP START"));
  Con.println(F("Dual G2 High Power Motor Shield, two motors"));
#if ROLE == ROLE_MASTER
#if SLAVES_CONNECTED > 1
  Con.println(F("role: MASTER, 2 slaves (Serial2, Serial1)"));
#else
  Con.println(F("role: MASTER, 1 slave (Serial2)"));
#endif
#elif ROLE == ROLE_SLAVE
  Con.println(F("role: SLAVE (master on Serial3)"));
#endif
  Con.print(F("motor PN ")); Con.print((long)MOTOR_PN);
  Con.print(F("  Ke=")); Con.print(MOTOR_KE, 3); Con.print(F(" R=")); Con.print(MOTOR_R, 2);
  Con.print(F(" V0=")); Con.println(MOTOR_V0, 2);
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
  applyBurstMode();

#if ROLE == ROLE_STANDALONE
  run = (START_RUNNING != 0);
#if START_RUNNING
  Con.println(F("auto-start: run = 1"));
#endif
#endif
#if ROLE != ROLE_SLAVE
#if START_IN_DRIVE
  driveMode = true; sel = SEL_ALL;
  Con.println(F("start in drive mode (sel=d)"));
#endif
  BT.begin(BT_BAUD);                                    // HC-05 on Serial3
#if BT_STATE_PIN >= 0
  pinMode(BT_STATE_PIN, INPUT);
#endif
#endif
#if ROLE == ROLE_MASTER
#if START_RUNNING
  Con.println(F("auto-start: run switches on when every slave answers"));
#endif
#if SLAVES_CONNECTED > 1
  Serial1.begin(115200);
#endif
  Serial2.begin(115200);
  for (uint8_t k = 0; k < NUM_SLAVES; k++) slaveLink[k].setCurrentLimit(100.0f);
#endif
#if ROLE == ROLE_SLAVE
  Serial3.begin(115200);
  masterLink.setRpmLimit(2.0f * motor[0].s.rpmMax);    // only a sanity check: setTarget() clamps to this board's rpmMax
#endif

  idFast   = sched.addTask(fastTask, FAST_US);
  idMedium = sched.addSlicedTask(mediumTask, MEDIUM_US, MEDIUM_SLICES, 1000);   // 1 ms phase: off the fast ticks
  idSlow   = sched.addSlicedTask(slowTask, SLOW_US, SLOW_SLICES, 5000);
  if (idFast < 0 || idMedium < 0 || idSlow < 0) {
    md.disableDrivers();
    Con.println(F("scheduler setup failed"));
    while (1);
  }
  sched.begin();                  // last thing in setup()
  Con.println(F("ready"));
}

void loop() {
  sched.run();                    // no delay() or other blocking calls in here
}
