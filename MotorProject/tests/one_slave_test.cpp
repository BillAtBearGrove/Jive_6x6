// Two-board host test: the real MotorCore.ino as a master with SLAVES_CONNECTED 1, plus one slave.
#include "Arduino.h"
#include <stdarg.h>
#include <string>

unsigned long g_us = 0;
unsigned long millis() { return g_us / 1000UL; }
unsigned long micros() { return g_us; }

#include "src/PID.h"
#include "src/MotorChannel.h"
#include "src/SliceScheduler/SliceScheduler.h"
#include "src/MotorLink/MotorLink.h"

#define BOARD_COMMON FakeSerial Serial, Serial1, Serial2, Serial3;
#define BOARD_PLANT  Plant g_plant[2]; bool g_driversEnabled = false;

#define START_RUNNING 0          // these tests start from "stopped"; the default (1) is tested in autostart_test / standalone_drive_test
#define SLAVES_CONNECTED 1
namespace M  { BOARD_COMMON
#include "DualG2HighPowerMotorShield.h"
  BOARD_PLANT
#undef ROLE
#define ROLE ROLE_MASTER
#include "MotorCore.ino"
}
#undef DUALG2_STUB_H
namespace S1 { BOARD_COMMON
#include "DualG2HighPowerMotorShield.h"
  BOARD_PLANT
#undef ROLE
#define ROLE ROLE_SLAVE
#include "MotorCore.ino"
}

static int failures = 0;
static void check(bool ok, const char* fmt, ...) {
  char b[260]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof b, fmt, a); va_end(a);
  printf("  %-96s %s\n", b, ok ? "ok" : "FAIL"); if (!ok) failures++;
}
static unsigned long T = 0;
static unsigned long bus[2] = {0, 0};
static void stepBoards(unsigned long dt) {
  T += dt;
  for (int b = 0; b < 2; b++) { g_us = bus[b] < T ? T : bus[b]; if (b == 0) M::loop(); else S1::loop(); bus[b] = g_us; }
}
static void runFor(double s) { unsigned long end = T + (unsigned long)(s * 1e6); while (T < end) stepBoards(100); }
static void sendM(const char* s) { M::Serial.feed(s); runFor(0.06); }
static bool has(FakeSerial& p, const char* s) { return p.out.find(s) != std::string::npos; }
template <class P> static double spdB(P& p, int board) { unsigned long now = bus[board] > T ? bus[board] : T; if ((long)(now - p.last) > 0) p.advance(now); return p.w; }
static void fourAt(const char* what, double target, double tol) {
  double v[4] = { spdB(M::g_plant[0], 0), spdB(M::g_plant[1], 0), spdB(S1::g_plant[0], 1), spdB(S1::g_plant[1], 1) };
  bool ok = true; for (int i = 0; i < 4; i++) if (fabs(v[i] - target) > tol) ok = false;
  check(ok, "%s: M1..M4 = %.0f %.0f %.0f %.0f rpm (target %.0f)", what, v[0], v[1], v[2], v[3], target);
}

int main() {
  srand(5);
  M::Serial2.peer = &S1::Serial3; S1::Serial3.peer = &M::Serial2;
  M::Serial2.capture = S1::Serial3.capture = false;
  for (int b = 0; b < 2; b++) { g_us = 0; if (b == 0) M::setup(); else S1::setup(); bus[b] = g_us; }
  T = bus[0] > bus[1] ? bus[0] : bus[1];
  FakeSerial* all[] = { &M::Serial, &M::Serial2, &S1::Serial, &S1::Serial3 };
  for (auto* x : all) { x->blockEvents = 0; x->blockedUs = 0; }

  printf("== one slave: boot ==\n");
  runFor(1.0);
  check(M::NUM_SLAVES == 1 && M::NUM_SEL == 4, "master built for 1 slave, 4 motors (NUM_SLAVES=%d NUM_SEL=%d)", M::NUM_SLAVES, M::NUM_SEL);
  check(M::slaveLink[0].linkOk() && S1::masterLink.linkOk(), "both directions of the link are up");
  check(has(M::Serial, "role: MASTER, 1 slave (Serial2)"), "banner says 1 slave");
  check(M::Serial1.bytesSent == 0, "nothing is ever sent on Serial1");

  printf("\n== drive M1..M4 ==\n");
  sendM("sel=a\n"); sendM("rpm=60\n");
  M::Serial.out.clear(); sendM("rpm\n");
  check(has(M::Serial, "rpm M1-4: 60.0 60.0 60.0 60.0") || has(M::Serial, "60.0 60.0 60.0 60.0"), "rpm lists four targets");
  sendM("sel=5\n");
  check(M::sel != 0 && M::sel <= 0x0F, "sel=5 is not accepted (only M1-M4 exist), sel=0x%02X", M::sel);
  sendM("sel=a\n");
  sendM("\n"); runFor(10.0);
  check(M::run, "run = 1 with only one slave connected");
  fourAt("after 10 s", 60.0, 4.0);

  printf("\n== budget with 4 motors ==\n");
  sendM("totalA=8\n"); runFor(1.0);
  float s = M::lastBudget[0] + M::lastBudget[1] + M::lastBudget[2] + M::lastBudget[3];
  check(s > 0 && s < 4 * 900.0f, "budgets computed for 4 motors: %.1f %.1f %.1f %.1f", M::lastBudget[0], M::lastBudget[1], M::lastBudget[2], M::lastBudget[3]);
  sendM("totalA=0\n");

  printf("\n== cable pull stops all four ==\n");
  M::Serial2.cut = true; S1::Serial3.cut = true; runFor(1.0);
  check(!M::run && M::remoteFault != 0, "master latches a fault and stops (remoteFault=0x%02X)", M::remoteFault);
  runFor(8.0); fourAt("all stopped", 0.0, 3.0);
  M::Serial2.cut = false; S1::Serial3.cut = false; runFor(0.5);
  M::Serial.out.clear(); sendM("r\n"); runFor(1.5);
  check(has(M::Serial, "remote fault cleared"), "r clears the link fault");
  sendM("\n"); runFor(8.0);
  check(M::run, "can start again");
  fourAt("running again", 60.0, 4.0);

  printf("\n== one-way cable failures while running ==\n");
  // commands to the slave lost (slave RX pin disconnected); its status still reaches the master
  sendM("sel=a\n"); sendM("rpm=60\n"); sendM("joy=0\n");
  sendM("\n"); runFor(0.2); if (!M::run) { M::remoteFault = 0; M::faultLatched = false; sendM("\n"); }
  runFor(8.0); fourAt("running", 60.0, 4.0);
  M::Serial2.cut = true; runFor(0.5);
  check(S1::masterLink.linkOk() == false && M::slaveLink[0].linkOk(), "master->slave cut: slave hears nothing, master still hears the slave");
  check(!M::run && (M::remoteFault & 0x04), "master latches LINK S1 and stops (remoteFault=0x%02X)", M::remoteFault);
  runFor(8.0); fourAt("all four stopped", 0.0, 3.0);
  M::Serial.out.clear(); sendM("\n");
  check(!M::run, "<enter> refused while the fault is latched");
  M::Serial2.cut = false; runFor(0.3);
  M::Serial.out.clear(); sendM("r\n"); runFor(1.5);
  check(has(M::Serial, "remote fault cleared"), "cable back, r clears it");
  // status from the slave lost (slave TX pin disconnected)
  sendM("\n"); runFor(8.0); fourAt("running again", 60.0, 4.0);
  S1::Serial3.cut = true; runFor(0.5);
  check(!M::run && (M::remoteFault & 0x04), "slave->master cut: master latches LINK S1 and stops");
  runFor(6.0); fourAt("all four stopped", 0.0, 3.0);
  S1::Serial3.cut = false; runFor(0.3); sendM("r\n"); runFor(1.5);
  check(M::remoteFault == 0, "cable back, r clears it");
  // pulling the command cable while NOT running must not latch anything, but starting is refused
  M::Serial2.cut = true; runFor(0.5);
  check(M::remoteFault == 0, "cut while stopped: no fault latched");
  M::Serial.out.clear(); sendM("\n");
  check(!M::run && has(M::Serial, "no link to slave 1"), "<enter> refused: slave does not hear the master");
  M::Serial2.cut = false; runFor(0.5);
  sendM("joy=1\n");

  printf("\n== start refused with the slave unplugged ==\n");
  sendM("\n"); runFor(6.0);
  M::Serial2.cut = true; S1::Serial3.cut = true; runFor(0.5);
  M::remoteFault = 0; M::Serial.out.clear(); sendM("\n");
  check(!M::run && has(M::Serial, "no link to slave 1"), "<enter> refused: no link to slave 1");
  M::Serial2.cut = false; S1::Serial3.cut = false;

  printf("\n== HC-05 joystick on Serial3 ==\n");
  auto joy = [&](const char* s, double t) { M::Serial3.feed(s); runFor(t); };
  sendM("sel=a\n"); sendM("joy\n");
  check(has(M::Serial, "joy on"), "joystick is on by default");
  M::Serial.out.clear();
  sendM("\n"); runFor(0.2);                                   // start (run was false after the refused start)
  if (!M::run) { M::remoteFault = 0; sendM("\n"); }
  joy("JOYSTICK:0,100\n", 0.05);
  check(M::rpmTarget[0] == 150.0f && M::remoteRpm[1] == 150.0f, "Y=100 -> %.1f rpm on M1, %.1f on slave R", M::rpmTarget[0], M::remoteRpm[1]);
  joy("JOYSTICK:10,-100\n", 0.05);
  check(M::rpmTarget[1] == -150.0f && M::remoteRpm[0] == -150.0f, "Y=-100 -> %.1f rpm", M::rpmTarget[1]);
  joy("JOYSTICK:0,3\n", 0.05);
  check(M::rpmTarget[0] == 0.0f, "Y=3 is inside the dead band -> %.1f", M::rpmTarget[0]);
  joy("JOYSTICK:0,52\n", 0.05);
  check(fabsf(M::rpmTarget[0] - 74.2f) < 0.3f, "Y=52 -> %.1f rpm (linear after the dead band)", M::rpmTarget[0]);
  joy("JOYSTICK:0,\n", 0.05); joy("garbage\n", 0.05); joy("JOYSTICK:5,40xyz\n", 0.05);
  check(fabsf(M::rpmTarget[0] - 74.2f) < 0.3f, "malformed lines are ignored (still %.1f)", M::rpmTarget[0]);
  joy("JOYSTICK:0,70", 0.1);                                  // no line terminator: a pause ends it
  check(fabsf(M::rpmTarget[0] - 102.6f) < 0.3f, "a message without a terminator is taken after a pause (%.1f)", M::rpmTarget[0]);
  runFor(5.0);                                                // stick held still: nothing is sent, STATE stays high
  check(fabsf(M::rpmTarget[0] - 102.6f) < 0.3f && M::joyFresh, "held still for 5 s with no messages: target stays %.1f", M::rpmTarget[0]);
  sendM("joy\n");
  check(has(M::Serial, "bt=connected"), "joy shows connected");
  g_btState = 0; runFor(0.15);
  check(fabsf(M::rpmTarget[0] - 102.6f) < 0.3f, "STATE low for 150 ms: still holding (debounce)");
  runFor(0.3);
  check(M::rpmTarget[0] == 0.0f && M::remoteRpm[0] == 0.0f && M::run && !M::joyFresh, "STATE low for 0.45 s -> targets 0, run stays 1");
  M::Serial.out.clear(); sendM("joy\n");
  check(has(M::Serial, "NOT connected"), "joy shows NOT connected");
  g_btState = 1; runFor(0.3); joy("JOYSTICK:0,100\n", 0.05);
  check(M::rpmTarget[0] == 150.0f, "phone reconnects, stick moved: speed returns");
  // half-open link: STATE stays high, no messages. joyStale off by default -> holds; on -> stops
  M::Serial.out.clear(); sendM("joy\n");
  check(has(M::Serial, "msg 0."), "joy shows the age of the last message");
  runFor(30.0);
  check(M::rpmTarget[0] == 150.0f, "joyStale off (default): a held stick is held for 30 s");
  sendM("joyStale=20\n"); runFor(0.5);
  check(M::rpmTarget[0] == 0.0f && M::remoteRpm[1] == 0.0f && M::run, "joyStale=20: stale held stick stopped, run stays 1");
  joy("JOYSTICK:0,100\n", 0.05);
  check(M::rpmTarget[0] == 150.0f, "stick moved again: control returns");
  for (int k = 0; k < 30; k++) { joy("JOYSTICK:0,100\n", 1.0); }
  check(M::rpmTarget[0] == 150.0f, "messages every second keep it alive");
  sendM("joyStale=0\n");
  runFor(0.3); joy("JOYSTICK:0,0\n", 0.2);
  M::Serial.out.clear(); sendM("joyRaw\n");
  check(has(M::Serial, "bad: 4A 4F 59 53 54 49 43 4B") && has(M::Serial, "\"JOYSTICK\""), "joyRaw shows the last rejected line (hex and text)");
  sendM("joy=0\n"); joy("JOYSTICK:0,100\n", 0.05);
  check(M::rpmTarget[0] == 0.0f, "joy=0: joystick ignored");
  sendM("rpm=40\n"); runFor(0.05);
  check(M::rpmTarget[0] == 40.0f, "typed rpm still works");
  sendM("joy=1\n"); joy("JOYSTICK:0,100\n", 0.05);
  check(M::rpmTarget[0] == 150.0f, "joy=1: joystick works again");
  joy("JOYSTICK:0,100\n", 10.0);                               // one message, then held still
  fourAt("driven at full stick", 150.0, 8.0);
  joy("JOYSTICK:0,0\n", 6.0);
  fourAt("stick centred", 0.0, 3.0);

  printf("\n== sel=d : joystick drive mode (left / right) ==\n");
  check(M::motor[0].s.rpmRampIncPerSec == 200.0f && M::motor[0].s.rpmRampDecPerSec == 200.0f, "rpmRamp Inc and Dec default to 200 rpm/s");
  g_btState = 1; sendM("joy=1\n"); sendM("joyStale=0\n");
  M::Serial.out.clear(); sendM("sel=d\n");
  check(M::driveMode && has(M::Serial, "motor selection = d (drive"), "sel=d switches to drive mode");
  if (!M::run) { M::remoteFault = 0; sendM("\n"); }
  auto LR = [&](const char* what, const char* msg, double eL, double eR) {
    joy(msg, 0.05);
    bool ok = fabs(M::rpmTarget[0] - eL) < 0.2 && fabs(M::remoteRpm[0] - eL) < 0.2 && fabs(M::rpmTarget[1] - eR) < 0.2 && fabs(M::remoteRpm[1] - eR) < 0.2;
    check(ok, "%-34s L: M1=%.1f M3=%.1f (want %.1f)  R: M2=%.1f M4=%.1f (want %.1f)", what, M::rpmTarget[0], M::remoteRpm[0], eL, M::rpmTarget[1], M::remoteRpm[1], eR);
  };
  sendM("joyDead=0\n");
  M::Serial.out.clear(); sendM("pctSpin\n");
  check(has(M::Serial, "pctSpin = 0.30"), "pctSpin default is 0.3");
  M::Serial.out.clear(); sendM("joyCurve\n"); sendM("spinCurve\n");
  check(has(M::Serial, "joyCurve = 1.50") && has(M::Serial, "spinCurve = 1.20"), "joyCurve defaults to 1.5, spinCurve to 1.2");
  sendM("pctSpin=0.75\n"); sendM("joyCurve=2\n"); sendM("spinCurve=2\n");     // the cases below use 0.75 / 2 / 2
  LR("0) centre (0,0)",             "JOYSTICK:0,0\n",      0, 0);
  LR("1) full forward (0,100)",     "JOYSTICK:0,100\n",  150, 150);
  LR("2) full backward (0,-100)",   "JOYSTICK:0,-100\n",-150,-150);
  LR("3) full right (100,0)",       "JOYSTICK:100,0\n",  112.5, -112.5);
  LR("4) full left (-100,0)",       "JOYSTICK:-100,0\n",-112.5,  112.5);
  LR("5) half radius forward (0,50)", "JOYSTICK:0,50\n",   37.5, 37.5);
  LR("6) 45 deg, half radius (50,50)", "JOYSTICK:50,50\n", 70.3125, 42.1875);
  LR("   45 deg, full radius (71,71)", "JOYSTICK:71,71\n", 140.625, 84.375);
  LR("   backward-right (50,-50)",  "JOYSTICK:50,-50\n", -42.1875, -70.3125);
  LR("   backward-left (-50,-50)",  "JOYSTICK:-50,-50\n", -70.3125, -42.1875);
  // continuity and limits: sweep the full circle in 1 degree steps, and the radius
  {
    double maxStep = 0, maxAbs = 0, prevL = 0, prevR = 0; bool first = true; int maxAt = 0;
    for (int d = 0; d <= 360; d++) {
      int x = (int)lround(100 * sin(d * M_PI / 180)), y = (int)lround(100 * cos(d * M_PI / 180));
      float L, R; M::joyDrive(x, y, L, R);
      if (!first) { double st = fmax(fabs(L - prevL), fabs(R - prevR)); if (st > maxStep) { maxStep = st; maxAt = d; } }
      first = false; prevL = L; prevR = R; maxAbs = fmax(maxAbs, fmax(fabs(L), fabs(R)));
    }
    int nearSide = (maxAt % 180 > 80 && maxAt % 180 < 100);
    check(maxStep < 12.0 && maxAbs <= 150.001 && nearSide, "full-circle sweep (1 deg): biggest step %.1f rpm at %d deg (steepest near sideways), peak %.1f rpm", maxStep, maxAt, maxAbs);
    double prevTop = -1; bool mono = true;
    for (int r = 0; r <= 100; r++) { float L, R; M::joyDrive(0, r, L, R); if (L < prevTop - 1e-3) mono = false; prevTop = L; }
    check(mono, "speed rises smoothly with radius (never falls)");
  }
  // dead band
  sendM("joyDead=5\n");
  LR("dead band: (3,3) is inside 5%",  "JOYSTICK:3,3\n", 0, 0);
  LR("dead band: (0,100) still full",  "JOYSTICK:0,100\n", 150, 150);
  sendM("joyDead=0\n");
  // tunable settings
  M::Serial.out.clear(); sendM("pctSpin=0.5\n");
  check(has(M::Serial, "pctSpin = 0.50"), "pctSpin=0.5 accepted");
  LR("pctSpin 0.5, full right",        "JOYSTICK:100,0\n", 75, -75);
  M::Serial.out.clear(); sendM("pctSpin=5\n");
  check(has(M::Serial, "pctSpin = 1.00"), "pctSpin=5 is limited to 1");
  LR("pctSpin 1, full right",          "JOYSTICK:100,0\n", 150, -150);
  M::Serial.out.clear(); sendM("pctSpin=0\n");
  check(has(M::Serial, "pctSpin = 0.10"), "pctSpin=0 is limited to 0.1");
  sendM("pctSpin=0.75\n");
  sendM("joyCurve=1\n");  LR("joyCurve 1 (linear), (0,50)", "JOYSTICK:0,50\n", 75, 75);
  sendM("joyCurve=3\n");  LR("joyCurve 3, (0,50)",           "JOYSTICK:0,50\n", 18.75, 18.75);
  sendM("joyCurve=2\n");
  sendM("spinCurve=1\n"); LR("spinCurve 1, (50,50)",         "JOYSTICK:50,50\n", 75 * (0.5 + 0.5 * 0.75), 75 * (0.5 - 0.5 * 0.75));
  sendM("spinCurve=2\n");
  M::Serial.out.clear(); sendM("spinCurve\n"); sendM("joyCurve\n"); sendM("joyDead\n");
  check(has(M::Serial, "spinCurve = 2.00") && has(M::Serial, "joyCurve = 2.00") && has(M::Serial, "joyDead = 0.00"), "names alone read the settings back");
  M::Serial.out.clear(); sendM("joyCurve=9\n");
  check(has(M::Serial, "joyCurve = 4.00"), "joyCurve limited to 4");
  sendM("joyCurve=2\n");
  // the 'drive' query and a typed rpm in drive mode
  joy("JOYSTICK:0,100\n", 0.05); M::Serial.out.clear(); sendM("drive\n");
  check(has(M::Serial, "drive on L=150.0 R=150.0 X=0 Y=100 spin=0.00"), "drive query shows the output");
  sendM("rpm=40\n");
  check(M::rpmTarget[0] == 40 && M::rpmTarget[1] == 40 && M::remoteRpm[0] == 40 && M::remoteRpm[1] == 40, "typed rpm in drive mode goes to all four");
  // the machine really follows: spin on the spot, then a gentle curve
  for (int k = 0; k < 40; k++) joy("JOYSTICK:100,0\n", 0.2);
  {
    double v[4] = { spdB(M::g_plant[0], 0), spdB(M::g_plant[1], 0), spdB(S1::g_plant[0], 1), spdB(S1::g_plant[1], 1) };
    check(fabs(v[0] - 112.5) < 5 && fabs(v[1] + 112.5) < 5 && fabs(v[2] - 112.5) < 5 && fabs(v[3] + 112.5) < 5,
          "spin right for 8 s: M1..M4 = %.0f %.0f %.0f %.0f rpm (want +112 -112 +112 -112)", v[0], v[1], v[2], v[3]);
  }
  // rpmRamp 200 rpm/s: a step from full forward to full backward takes about 300/200 = 1.5 s
  for (int k = 0; k < 10; k++) joy("JOYSTICK:0,100\n", 0.2);
  joy("JOYSTICK:0,-100\n", 0.5);
  double mid = spdB(M::g_plant[0], 0);
  check(mid > -20 && mid < 120, "forward -> backward step is ramped, not instant (0.5 s later M1 = %.0f rpm)", mid);
  for (int k = 0; k < 20; k++) joy("JOYSTICK:0,-100\n", 0.2);
  fourAt("full backward", -150.0, 8.0);
  // link loss in drive mode
  joy("JOYSTICK:60,80\n", 0.05);
  g_btState = 0; runFor(0.5);
  check(M::rpmTarget[0] == 0 && M::rpmTarget[1] == 0 && M::remoteRpm[0] == 0 && M::remoteRpm[1] == 0 && M::run, "phone lost in drive mode: all four targets 0, run stays 1");
  g_btState = 1; runFor(0.3);
  joy("JOYSTICK:0,100\n", 0.05);
  check(M::rpmTarget[0] == 150, "reconnected, stick moved: drives again");
  // back to single-motor selection
  sendM("rpm=0\n");                                          // still in drive mode: zeroes all four
  M::Serial.out.clear(); sendM("sel=1\n");
  check(!M::driveMode && has(M::Serial, "motor selection = 1"), "sel=1 leaves drive mode");
  joy("JOYSTICK:0,100\n", 0.05);
  check(M::rpmTarget[0] == 150 && M::rpmTarget[1] == 0 && M::remoteRpm[0] == 0, "sel=1: the stick's Y drives only M1 (old behaviour)");
  joy("JOYSTICK:100,0\n", 0.05);
  check(M::rpmTarget[0] == 0 && M::rpmTarget[1] == 0, "sel=1: X is ignored");
  M::Serial.out.clear(); sendM("sel=x\n");
  check(has(M::Serial, "or d (drive)"), "bad sel value prints the choices");
  sendM("sel=d\n"); sendM("rpm=0\n"); for (int k = 0; k < 40; k++) joy("JOYSTICK:0,0\n", 0.2);
  fourAt("stick centred", 0.0, 3.0);

  long b = 0; for (auto* x : all) b += x->blockEvents;
  check(b == 0, "no serial print blocked (%ld events)", b);
  printf("\n%s (%d failures)\n", failures ? "FAILED" : "ALL PASSED", failures);
  return failures != 0;
}
