// Three-board host test: the real MotorCore.ino compiled three times (master, slave 1, slave 2),
// each in its own namespace with its own clock, serial ports, shield and motors, joined by
// simulated cables (87 us per byte, with optional cut / dropped bytes / flipped bits).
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
#undef DUALG2_STUB_H
namespace S2 { BOARD_COMMON
#include "DualG2HighPowerMotorShield.h"
  BOARD_PLANT
#undef ROLE
#define ROLE ROLE_SLAVE
#include "MotorCore.ino"
}

// ---------------------------------------------------------------------------- harness
static int failures = 0;
static void check(bool ok, const char* fmt, ...) {
  char b[260]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof b, fmt, a); va_end(a);
  printf("  %-96s %s\n", b, ok ? "ok" : "FAIL"); if (!ok) failures++;
}

static unsigned long T = 0;                    // simulated wall time
static unsigned long bus[3] = {0, 0, 0};       // each board's own clock (its driver calls cost time)
static bool masterAlive = true;
static void (*hook)() = nullptr;               // called every step (sampling in tests)

static void stepBoards(unsigned long dt) {
  T += dt;
  for (int b = 0; b < 3; b++) {
    if (b == 0 && !masterAlive) continue;
    g_us = bus[b] < T ? T : bus[b];
    if (b == 0) M::loop(); else if (b == 1) S1::loop(); else S2::loop();
    bus[b] = g_us;
  }
  if (hook) hook();
}
static void runFor(double s) { unsigned long end = T + (unsigned long)(s * 1e6); while (T < end) stepBoards(100); }
static void sendM(const char* s)  { M::Serial.feed(s);  runFor(0.06); }
static void sendS1(const char* s) { S1::Serial.feed(s); runFor(0.06); }
static void sendS2(const char* s) { S2::Serial.feed(s); runFor(0.06); }
static bool has(FakeSerial& p, const char* s) { return p.out.find(s) != std::string::npos; }
template <class P> static double spdB(P& p, int board) { unsigned long now = bus[board] > T ? bus[board] : T; if ((long)(now - p.last) > 0) p.advance(now); return p.w; }

static void sixAt(const char* what, double target, double tol) {
  double v[6] = { spdB(M::g_plant[0], 0), spdB(M::g_plant[1], 0), spdB(S1::g_plant[0], 1), spdB(S1::g_plant[1], 1), spdB(S2::g_plant[0], 2), spdB(S2::g_plant[1], 2) };
  bool ok = true; for (int i = 0; i < 6; i++) if (fabs(v[i] - target) > tol) ok = false;
  check(ok, "%s: M1..M6 = %.0f %.0f %.0f %.0f %.0f %.0f rpm (target %.0f)", what, v[0], v[1], v[2], v[3], v[4], v[5], target);
}
static double sumAmps() {
  return M::motor[0].ampsFast() + M::motor[1].ampsFast() + S1::motor[0].ampsFast() + S1::motor[1].ampsFast() + S2::motor[0].ampsFast() + S2::motor[1].ampsFast();
}
template <class P> static void lockOne(P& p, bool on, double R) { p.locked = on; p.R = R; }
static void lockAll(bool on, double R) {
  for (int i = 0; i < 2; i++) { lockOne(M::g_plant[i], on, R); lockOne(S1::g_plant[i], on, R); lockOne(S2::g_plant[i], on, R); }
}
static long blocks() {
  return M::Serial.blockEvents + M::Serial1.blockEvents + M::Serial2.blockEvents + M::Serial3.blockEvents +
         S1::Serial.blockEvents + S1::Serial3.blockEvents + S2::Serial.blockEvents + S2::Serial3.blockEvents;
}
static void cableSet(double drop, double flip) {
  FakeSerial* p[4] = { &M::Serial2, &S1::Serial3, &M::Serial1, &S2::Serial3 };
  for (auto* x : p) { x->dropProb = drop; x->flipProb = flip; }
}

static double maxSlaveTarget = 0; static bool slaveTargetBad = false;
static void sampleTargets() {
  for (int i = 0; i < 2; i++) {
    float a = S1::rpmTarget[i], b = S2::rpmTarget[i];
    if (fabsf(a) > maxSlaveTarget) maxSlaveTarget = fabsf(a);
    if (fabsf(b) > maxSlaveTarget) maxSlaveTarget = fabsf(b);
    if (!(a == 0.0f || fabsf(a) == 60.0f) || !(b == 0.0f || fabsf(b) == 60.0f)) slaveTargetBad = true;
  }
}

int main() {
  srand(777);
  // cables: master Serial2 <-> slave 1 Serial3, master Serial1 <-> slave 2 Serial3
  M::Serial2.peer = &S1::Serial3; S1::Serial3.peer = &M::Serial2;
  M::Serial1.peer = &S2::Serial3; S2::Serial3.peer = &M::Serial1;
  M::Serial1.capture = M::Serial2.capture = S1::Serial3.capture = S2::Serial3.capture = false;
  M::Serial3.capture = S1::Serial1.capture = S1::Serial2.capture = S2::Serial1.capture = S2::Serial2.capture = false;

  for (int b = 0; b < 3; b++) { g_us = 0; if (b == 0) M::setup(); else if (b == 1) S1::setup(); else S2::setup(); bus[b] = g_us; }
  T = bus[0]; if (bus[1] > T) T = bus[1]; if (bus[2] > T) T = bus[2];

  FakeSerial* all[8] = { &M::Serial, &M::Serial1, &M::Serial2, &M::Serial3, &S1::Serial, &S1::Serial3, &S2::Serial, &S2::Serial3 };
  for (auto* x : all) { x->blockEvents = 0; x->blockedUs = 0; }   // setup() may block, that is fine
  printf("== 1. boot and links ==\n");
  runFor(1.0);
  check(M::slaveLink[0].linkOk() && M::slaveLink[1].linkOk(), "master hears both slaves (status packets)");
  check(S1::masterLink.linkOk() && S2::masterLink.linkOk(), "both slaves hear the master (command packets)");
  check(has(M::Serial, "role: MASTER") && has(S1::Serial, "role: SLAVE"), "each board announces its role");
  check(!M::run && M::remoteFault == 0 && !S1::faultLatched && !S2::faultLatched, "no faults at start, nothing running");

  printf("\n== 2. driving all six motors from the master ==\n");
  M::Serial.out.clear(); sendM("sel=a\n"); sendM("rpm=60\n");
  check(has(M::Serial, "rpm target = 60.0 on motor all"), "rpm=60 with sel=a is applied to all six");
  M::Serial.out.clear(); sendM("rpm\n");
  check(has(M::Serial, "rpm M1-6: 60.0 60.0 60.0 60.0 60.0 60.0"), "rpm alone lists all six targets");
  sendM("\n"); runFor(10.0);
  check(M::run, "run = 1");
  sixAt("after 10 s", 60.0, 4.0);
  check(S1::run && S2::run, "slaves are 'running' because the master is");

  printf("\n== 3. one motor at a time ==\n");
  sendM("sel=4\n"); sendM("rpm=30\n"); runFor(8.0);
  check(fabs(spdB(S1::g_plant[1], 1) - 30.0) < 3.0 && fabs(spdB(S1::g_plant[0], 1) - 60.0) < 4.0 && fabs(spdB(S2::g_plant[0], 2) - 60.0) < 4.0,
        "sel=4 rpm=30: slave 1 R at %.0f, the other five stay at 60 (%.0f, %.0f)", spdB(S1::g_plant[1], 1), spdB(S1::g_plant[0], 1), spdB(S2::g_plant[0], 2));
  sendM("sel=a\n"); sendM("rpm=60\n"); runFor(6.0);

  printf("\n== 4. what the commands do and do not reach ==\n");
  M::Serial.out.clear(); sendM("sel=3\n"); sendM("Kp=0.5\n");
  check(has(M::Serial, "settings: type them on that board's USB") && M::motor[0].s.Kp == 0.1f, "settings for a slave motor are refused on the master");
  sendM("sel=b\n");
  S1::Serial.out.clear(); sendS1("\n"); sendS1("rpm=50\n");
  check(has(S1::Serial, "slave: run comes from the master") && has(S1::Serial, "slave: speed comes from the master"), "a slave's own <enter> and rpm are refused");
  S1::Serial.out.clear(); sendS1("limitA=12\n");
  check(S1::motor[0].s.currentLimitA == 12.0f && M::motor[0].s.currentLimitA == 15.0f, "a slave's settings can be changed on its own USB (master unchanged)");
  sendS1("limitA=15\n"); runFor(1.0);
  sixAt("still running", 60.0, 4.0);

  printf("\n== 5. master stops: a stop command reaches the slaves ==\n");
  sendM("\n"); runFor(10.0);
  sixAt("after <enter>", 0.0, 3.0);
  check(!M::run && M::remoteFault == 0, "stopped cleanly, no fault");

  printf("\n== 6. cable pulled on slave 1 while running ==\n");
  sendM("\n"); runFor(8.0); sixAt("running again", 60.0, 4.0);
  M::Serial.out.clear();
  M::Serial2.cut = true; S1::Serial3.cut = true;               // both directions
  unsigned long t0 = T; int guard = 0;
  while (M::remoteFault == 0 && guard++ < 5000) runFor(0.001);
  double detect = (T - t0) * 1e-6;
  check((M::remoteFault & 4) && detect > 0.09 && detect < 0.25, "master latches 'link to S1 lost' %.0f ms after the cut (timeout 100 ms)", detect * 1000);
  check(!M::run, "run cleared, all six ramp down");
  runFor(10.0);
  sixAt("10 s after the cut", 0.0, 3.0);
  check(spdB(S1::g_plant[0], 1) < 3.0 && spdB(S1::g_plant[1], 1) < 3.0, "slave 1 stopped itself with no master (failsafe): %.1f, %.1f rpm", spdB(S1::g_plant[0], 1), spdB(S1::g_plant[1], 1));
  check(has(M::Serial, "FAULT LINK S1 - send r to clear"), "master prints FAULT LINK S1");
  M::Serial.out.clear(); sendM("\n");
  check(has(M::Serial, "fault latched, send r") && !M::run, "<enter> refused while the fault is latched");
  M::Serial.out.clear(); sendM("r\n"); runFor(1.5);
  check(M::remoteFault != 0 && has(M::Serial, "remote fault still present"), "r with the cable still cut: not cleared, and it says so");
  M::Serial2.cut = false; S1::Serial3.cut = false; runFor(0.5);
  M::Serial.out.clear(); sendM("r\n"); runFor(0.5);
  check(M::remoteFault == 0 && has(M::Serial, "remote fault cleared"), "after reconnecting, r clears it");
  sendM("\n"); runFor(10.0);
  sixAt("restarted", 60.0, 4.0);

  printf("\n== 7. only the slave-to-master wire cut ==\n");
  S1::Serial3.cut = true; guard = 0; while (M::remoteFault == 0 && guard++ < 5000) runFor(0.001);
  check((M::remoteFault & 4) && !M::run, "master notices it no longer hears slave 1 and stops everything");
  runFor(8.0); sixAt("all stopped", 0.0, 3.0);
  S1::Serial3.cut = false; runFor(0.3); sendM("r\n"); runFor(0.5);
  check(M::remoteFault == 0, "cleared after reconnecting");

  printf("\n== 8. slave 2 driver fault (motor R) ==\n");
  sendM("\n"); runFor(8.0); sixAt("running", 60.0, 4.0);
  M::Serial.out.clear(); S2::Serial.out.clear();
  S2::g_plant[1].fault = true; runFor(0.5);
  check(S2::faultLatched && !S2::g_driversEnabled && S2::faultM2 && !S2::faultM1, "slave 2 latches the fault and disables its drivers");
  check((M::remoteFault & 2) && !M::run, "master latches 'S2 fault' within 0.5 s and clears run");
  runFor(10.0);
  check(spdB(M::g_plant[0], 0) < 3.0 && spdB(M::g_plant[1], 0) < 3.0 && spdB(S1::g_plant[0], 1) < 3.0 && spdB(S1::g_plant[1], 1) < 3.0 && spdB(S2::g_plant[0], 2) < 3.0 && spdB(S2::g_plant[1], 2) < 3.0,
        "all six motors stopped (%.1f %.1f %.1f %.1f %.1f %.1f)", spdB(M::g_plant[0], 0), spdB(M::g_plant[1], 0), spdB(S1::g_plant[0], 1), spdB(S1::g_plant[1], 1), spdB(S2::g_plant[0], 2), spdB(S2::g_plant[1], 2));
  check(has(M::Serial, "FAULT S2 - send r to clear") && has(S2::Serial, "FAULT M2 - send r to clear"), "master prints FAULT S2, slave 2 prints FAULT M2");
  M::Serial.out.clear(); sendM("r\n"); runFor(1.5);
  check(S2::faultLatched && M::remoteFault != 0, "r while the fault is still there does not clear anything");
  S2::g_plant[1].fault = false; M::Serial.out.clear(); sendM("r\n"); runFor(1.0);
  check(!S2::faultLatched && S2::g_driversEnabled && M::remoteFault == 0 && has(M::Serial, "remote fault cleared"), "fault gone + r: slave 2 re-enables, master clears");
  sendM("\n"); runFor(10.0); sixAt("running again", 60.0, 4.0);

  printf("\n== 9. overcurrent trip on slave 1 (motor L stalls with a high limit) ==\n");
  S1::Serial.out.clear(); sendS1("limitA=40\n"); S1::Serial.out.clear();
  S1::g_plant[0].R = 0.65; S1::g_plant[0].locked = true;
  guard = 0; while (!S1::faultLatched && guard++ < 3000) runFor(0.001);
  check(S1::faultLatched && S1::faultOC && S1::faultM1, "slave 1 trips on overcurrent (M1)");
  runFor(0.5);
  check((M::remoteFault & 1) && !M::run, "master latches the slave 1 fault");
  runFor(10.0);
  check(spdB(M::g_plant[0], 0) < 3.0 && spdB(S2::g_plant[1], 2) < 3.0, "the other boards ramped to zero (%.1f, %.1f rpm)", spdB(M::g_plant[0], 0), spdB(S2::g_plant[1], 2));
  S1::g_plant[0].locked = false; S1::g_plant[0].R = 1.12; sendS1("limitA=15\n");
  sendM("r\n"); runFor(1.5);
  check(!S1::faultLatched && M::remoteFault == 0, "cleared with r from the master");

  printf("\n== 10. master's own fault stops the slaves ==\n");
  sendM("\n"); runFor(8.0); sixAt("running", 60.0, 4.0);
  M::g_plant[0].fault = true; runFor(10.0);
  check(M::faultLatched && !M::g_driversEnabled, "master latches its own driver fault");
  check(spdB(S1::g_plant[0], 1) < 3.0 && spdB(S2::g_plant[1], 2) < 3.0 && spdB(M::g_plant[1], 0) < 3.0, "the slaves and the other master motor ramped to zero (%.1f, %.1f, %.1f)", spdB(S1::g_plant[0], 1), spdB(S2::g_plant[1], 2), spdB(M::g_plant[1], 0));
  M::g_plant[0].fault = false; sendM("r\n"); runFor(0.5);
  check(!M::faultLatched, "cleared");

  printf("\n== 11. master dies while the slaves are running ==\n");
  sendM("\n"); runFor(8.0); sixAt("running", 60.0, 4.0);
  M::Serial1.cut = M::Serial2.cut = true; runFor(10.0);   // the master's transmitters go silent
  check(spdB(S1::g_plant[0], 1) < 3.0 && spdB(S1::g_plant[1], 1) < 3.0 && spdB(S2::g_plant[0], 2) < 3.0 && spdB(S2::g_plant[1], 2) < 3.0,
        "slaves ramp to 0 on their own (%.1f %.1f %.1f %.1f rpm)", spdB(S1::g_plant[0], 1), spdB(S1::g_plant[1], 1), spdB(S2::g_plant[0], 2), spdB(S2::g_plant[1], 2));
  check(!S1::masterLink.linkOk(), "slave knows the link is down");
  M::Serial1.cut = M::Serial2.cut = false; runFor(0.5);

  printf("\n== 12. starting needs both links ==\n");
  M::run = false; M::remoteFault = 0; M::Serial2.cut = true; S1::Serial3.cut = true; runFor(0.5);
  M::Serial.out.clear(); sendM("\n");
  check(!M::run && has(M::Serial, "no link to slave 1"), "<enter> refused: no link to slave 1");
  M::Serial2.cut = false; S1::Serial3.cut = false; runFor(0.5);
  sendM("\n"); check(M::run, "and accepted once the cable is back");
  runFor(8.0); sixAt("running", 60.0, 4.0);

  printf("\n== 13. noisy cables (0.2 %% of bytes lost, 0.2 %% flipped, both directions, 30 s) ==\n");
  cableSet(0.002, 0.002); maxSlaveTarget = 0; slaveTargetBad = false; hook = sampleTargets;
  long goodBefore = M::slaveLink[0].goodPackets() + S1::masterLink.goodPackets();
  long badBefore  = M::slaveLink[0].badPackets()  + S1::masterLink.badPackets();
  runFor(30.0); hook = nullptr; cableSet(0, 0);
  long good = M::slaveLink[0].goodPackets() + S1::masterLink.goodPackets() - goodBefore;
  long bad  = M::slaveLink[0].badPackets()  + S1::masterLink.badPackets()  - badBefore;
  printf("  (info) slave 1 link, 30 s: %ld good packets, %ld rejected\n", good, bad);
  check(M::remoteFault == 0 && M::run, "no false link-lost fault and still running");
  check(!slaveTargetBad && maxSlaveTarget == 60.0, "the slaves only ever saw 0 or 60 rpm, never a corrupted value (max %.1f)", maxSlaveTarget);
  sixAt("speeds held", 60.0, 4.0);

  printf("\n== 14. shared current budget, all six motors stalled at 140 rpm ==\n");
  cableSet(0, 0);
  M::Serial.out.clear(); sendM("rpm=140\n"); runFor(8.0);
  sendM("totalA=30\n");
  check(M::totalA == 30.0f, "totalA=30 set");
  lockAll(true, 0.65);
  double peakSum = 0, over45 = 0, over60 = 0;
  for (int k = 0; k < 150; k++) { runFor(0.01); double a = sumAmps(); if (a > peakSum) peakSum = a; if (a > 45.0) over45 += 0.01; if (a > 60.0) over60 += 0.01; }
  printf("  (info) time the total was above 45 A: %.0f ms, above 60 A: %.0f ms (before the budget could react)\n", over45 * 1000, over60 * 1000);
  runFor(3.0);
  double lo = 1e9, hi = -1e9, sum = 0; int n = 0;
  for (int k = 0; k < 200; k++) { runFor(0.01); double a = sumAmps(); lo = a < lo ? a : lo; hi = a > hi ? a : hi; sum += a; n++; }
  printf("  (info) total current: peak %.1f A in the first 1.5 s, then mean %.1f A, range %.1f..%.1f A over 2 s\n", peakSum, sum / n, lo, hi);
  check(fabs(sum / n - 30.0) < 3.0, "the six together settle at the 30 A budget (mean %.1f A)", sum / n);
  double each[6] = { M::motor[0].ampsFast(), M::motor[1].ampsFast(), S1::motor[0].ampsFast(), S1::motor[1].ampsFast(), S2::motor[0].ampsFast(), S2::motor[1].ampsFast() };
  bool even = true; for (int i = 0; i < 6; i++) if (fabs(each[i] - 5.0) > 1.5) even = false;
  check(even, "each motor about 5 A: %.1f %.1f %.1f %.1f %.1f %.1f", each[0], each[1], each[2], each[3], each[4], each[5]);
  check(hi - lo < 4.0, "and it is steady (spread %.1f A)", hi - lo);
  check(M::remoteFault == 0 && M::run && !S1::faultLatched && !S2::faultLatched && !M::faultLatched, "no trip, no fault while limited");
  M::Serial.out.clear(); sendM("m\n"); runFor(0.5);
  check(has(M::Serial, "budget:") && has(M::Serial, "S1 link=ok") && has(M::Serial, "S2 link=ok"), "m shows the links and the budgets");
  printf("  (info) m output:\n%s", M::Serial.out.c_str());
  sendM("totalA=0\n"); runFor(4.0);
  double free_ = sumAmps();
  check(free_ > 70.0, "budget off: each motor is limited only by its own 15 A setting (total %.1f A)", free_);
  lockAll(false, 1.12); sendM("rpm=60\n"); runFor(10.0);
  sixAt("released and back at", 60.0, 5.0);

  printf("\n== 15. budget with one hog: M3 stalled, the rest running free (totalA = 12) ==\n");
  sendM("totalA=12\n"); S1::g_plant[0].R = 0.65; S1::g_plant[0].locked = true; runFor(6.0);
  double hog = S1::motor[0].ampsFast(), others = sumAmps() - hog;
  printf("  (info) stalled motor %.1f A, other five %.1f A together, total %.1f A\n", hog, others, sumAmps());
  check(fabs(sumAmps() - 12.0) < 1.5, "total settles at the 12 A budget (%.1f A)", sumAmps());
  check(fabs(hog - (12.0 - others)) < 1.5 && hog < 14.0, "the stalled motor gets what the others leave (%.1f A of %.1f)", hog, 12.0 - others);
  check(fabs(spdB(M::g_plant[0], 0) - 60.0) < 4.0 && fabs(spdB(S2::g_plant[1], 2) - 60.0) < 4.0, "the free-running motors keep their speed (%.0f, %.0f rpm)", spdB(M::g_plant[0], 0), spdB(S2::g_plant[1], 2));
  S1::g_plant[0].locked = false; S1::g_plant[0].R = 1.12; sendM("totalA=0\n"); runFor(5.0);

  printf("\n== 16. joystick drive mode on all six (left = M1,M3,M5, right = M2,M4,M6) ==\n");
  g_btState = 1;
  sendM("joyDead=0\n"); sendM("pctSpin=0.75\n"); sendM("joyCurve=2\n"); sendM("spinCurve=2\n"); sendM("sel=d\n");   // these cases use 0.75 / 2 / 2
  if (!M::run) { M::remoteFault = 0; sendM("\n"); runFor(0.3); }
  auto six = [&](const char* what, double eL, double eR, double tol) {
    double v[6] = { spdB(M::g_plant[0], 0), spdB(M::g_plant[1], 0), spdB(S1::g_plant[0], 1), spdB(S1::g_plant[1], 1), spdB(S2::g_plant[0], 2), spdB(S2::g_plant[1], 2) };
    bool ok = true; for (int i = 0; i < 6; i++) if (fabs(v[i] - ((i % 2 == 0) ? eL : eR)) > tol) ok = false;
    check(ok, "%s: L = %.0f %.0f %.0f  R = %.0f %.0f %.0f rpm (want L %.0f, R %.0f)", what, v[0], v[2], v[4], v[1], v[3], v[5], eL, eR);
  };
  for (int k = 0; k < 40; k++) { M::Serial3.feed("JOYSTICK:0,100\n"); runFor(0.2); }
  six("full forward", 150, 150, 6);
  for (int k = 0; k < 40; k++) { M::Serial3.feed("JOYSTICK:100,0\n"); runFor(0.2); }
  six("spin right", 112.5, -112.5, 6);
  for (int k = 0; k < 40; k++) { M::Serial3.feed("JOYSTICK:-50,50\n"); runFor(0.2); }
  six("forward-left curve (-50,50)", 42.19, 70.31, 6);
  g_btState = 0; runFor(8.0);
  six("phone lost", 0, 0, 3);
  check(M::run, "run stays 1 after the phone is lost");
  g_btState = 1; runFor(0.5); sendM("sel=a\n"); sendM("rpm=0\n");

  printf("\n== slaves have no joystick / drive mode ==\n");
  S1::Serial.out.clear(); sendS1("sel=d\n"); sendS1("joy\n"); sendS1("drive\n");
  check(!S1::driveMode && has(S1::Serial, "sel=1, sel=2 or sel=b") && !has(S1::Serial, "joystick") && !has(S1::Serial, "drive on"), "a slave refuses sel=d and has no joy / drive commands");
  S1::Serial.out.clear(); S1::Serial.blockEvents = 0; sendS1("h\n"); runFor(1.5);
  check(has(S1::Serial, "SLAVE:") && !has(S1::Serial, "pctSpin") && !has(S1::Serial, "joystick"), "a slave's help has no joystick lines");

  printf("\n== TX buffers ==\n");
  check(blocks() == 0, "no print or link send ever blocked on any of the six USB/link ports (%ld events)", blocks());
  printf("  (info) packets skipped for lack of TX room: master->S1 %lu, master->S2 %lu, S1->master %lu, S2->master %lu\n",
         (unsigned long)M::slaveLink[0].skippedSends(), (unsigned long)M::slaveLink[1].skippedSends(), (unsigned long)S1::masterLink.skippedSends(), (unsigned long)S2::masterLink.skippedSends());

  printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
