// Auto-start test: master with START_RUNNING 1 and START_IN_DRIVE 1 (+ one slave).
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

#define SLAVES_CONNECTED 1
#define START_RUNNING 1
#define START_IN_DRIVE 1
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
  srand(9);
  M::Serial2.peer = &S1::Serial3; S1::Serial3.peer = &M::Serial2;
  M::Serial2.capture = S1::Serial3.capture = false;

  printf("== A. boot with the slave connected ==\n");
  for (int b = 0; b < 2; b++) { g_us = 0; if (b == 0) M::setup(); else S1::setup(); bus[b] = g_us; }
  T = bus[0] > bus[1] ? bus[0] : bus[1];
  check(M::driveMode && M::sel == M::SEL_ALL, "starts in drive mode (sel=d)");
  check(has(M::Serial, "start in drive mode") && has(M::Serial, "auto-start: run switches on"), "boot banner mentions both");
  check(!M::run && M::runPending, "run is still off right after setup (waiting for the slave)");
  runFor(1.5);
  check(M::run && !M::runPending && M::remoteFault == 0 && !M::faultLatched, "run switched on by itself, no fault (run=%d remoteFault=0x%02X)", M::run, M::remoteFault);
  check(has(M::Serial, "all slaves answering: run = 1 (auto-start)"), "it said so on the serial monitor");
  M::Serial3.feed("JOYSTICK:0,100\n"); runFor(5.0);
  check(M::rpmTarget[0] == 150.0f && fabs(spdB(M::g_plant[0], 0) - 150) < 6 && fabs(spdB(S1::g_plant[1], 1) - 150) < 6, "the stick drives straight away (M1 %.0f, M4 %.0f rpm)", spdB(M::g_plant[0], 0), spdB(S1::g_plant[1], 1));
  M::Serial3.feed("JOYSTICK:0,0\n"); runFor(3.0);

  printf("\n== B. the slave is not answering at power-up: wait, never fault ==\n");
  // like a power-up with the cable out: the link is already down when "pending" is set
  M::run = false; M::Serial2.cut = true; S1::Serial3.cut = true; runFor(0.4);
  M::Serial.out.clear(); M::runPending = true;
  runFor(5.0);
  check(!M::run && M::runPending && M::remoteFault == 0, "5 s with no slave: still waiting, no fault latched (run=%d, remoteFault=0x%02X)", M::run, M::remoteFault);
  M::Serial2.cut = false; S1::Serial3.cut = false; runFor(1.5);
  check(M::run && M::remoteFault == 0, "cable connected: run switches on by itself");

  printf("\n== C. <enter> while waiting cancels the auto-start ==\n");
  M::run = false; M::Serial2.cut = true; S1::Serial3.cut = true; runFor(0.5);
  M::runPending = true; M::Serial.out.clear(); sendM("\n");
  check(!M::runPending && !M::run && has(M::Serial, "no link to slave 1"), "<enter> refused (no link) and the pending auto-start is cancelled");
  M::Serial2.cut = false; S1::Serial3.cut = false; runFor(1.5);
  check(!M::run, "when the cable comes back it stays stopped (nothing starts by itself)");
  sendM("\n"); runFor(0.3);
  check(M::run, "<enter> starts it as usual");

  printf("\n== D. a fault cancels it too; r does not restart it by itself ==\n");
  M::Serial2.cut = true; S1::Serial3.cut = true; runFor(1.0);
  check(!M::run && (M::remoteFault & 0x04), "cable pulled while running: fault latched as before");
  M::Serial2.cut = false; S1::Serial3.cut = false; runFor(0.3);
  sendM("r\n"); runFor(1.5);
  check(M::remoteFault == 0 && !M::run && !M::runPending, "after r: cleared, stopped, no auto-restart");

  long b = 0; FakeSerial* all[] = { &M::Serial, &M::Serial2, &S1::Serial, &S1::Serial3 }; for (auto* x : all) b += x->blockEvents;
  printf("\n%s (%d failures)\n", failures ? "FAILED" : "ALL PASSED", failures);
  return failures != 0;
}
