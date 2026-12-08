// PID plot test (psel/pscale). Based on the real-defaults harness: rpmMax 100, limitV 12 V, limitA 6 A, pctSpin 0.3, joyCurve 1.5, spinCurve 1.2,
// standalone, drive mode, run on at power-up. Checks what the 12 V cap does to the joystick range.
#include <stdarg.h>
#include <string>
#include "Arduino.h"
#include "DualG2HighPowerMotorShield.h"

unsigned long g_us = 0;
unsigned long millis() { return g_us / 1000UL; }
unsigned long micros() { return g_us; }
FakeSerial Serial, Serial1, Serial2, Serial3;
Plant g_plant[2];
bool g_driversEnabled = false;

#include "MotorCore.ino"

static int failures = 0;
static void check(bool ok, const char* fmt, ...) {
  char b[260]; va_list a; va_start(a, fmt); vsnprintf(b, sizeof b, fmt, a); va_end(a);
  printf("  %-100s %s\n", b, ok ? "ok" : "FAIL"); if (!ok) failures++;
}
static void runFor(double s) { unsigned long end = g_us + (unsigned long)(s * 1e6); while ((long)(end - g_us) > 0) { loop(); g_us += 100; } }
static void send(const char* s) { Serial.feed(s); runFor(0.06); }
static void joy(const char* s, double t) { Serial3.feed(s); runFor(t); }
static bool has(const char* s) { return Serial.out.find(s) != std::string::npos; }
static double spd(int i) { if ((long)(g_us - g_plant[i].last) > 0) g_plant[i].advance(g_us); return g_plant[i].w; }
// keep the stick message coming like a moving stick, for t seconds
static void hold(const char* msg, double t) { for (double x = 0; x < t; x += 0.2) joy(msg, 0.2); }

int main() {
  setup();
  for (int i = 0; i < 2; i++) { g_plant[i].Ke = motor[i].s.Ke; g_plant[i].R = motor[i].s.R; g_plant[i].V0 = motor[i].s.V0; } Serial.blockEvents = 0;   // the simulated motor is the configured motor
  runFor(0.5);
  printf("== psel / pscale ==\n");
  Serial.out.clear(); send("psel\n"); send("pscale\n"); send("tau\n");
  check(has("psel = 0") && has("pscale = 1.000") && has("tau: M1=0.1"), "psel 0, pscale 1, tau 0.1 by default");
  send("sel=d\n"); send("sel=1\n"); send("rpm=80\n"); send("run\n");
  if (!run) send("\n");
  send("p\n"); runFor(2.0);
  Serial.out.clear(); runFor(0.5);
  check(has("I1:") && has("f2:") && !has("rc:"), "psel=0: the existing plot");
  send("psel=1\n"); Serial.out.clear(); runFor(0.5);
  check(has("rc:") && has(",r:") && has(",e:") && has(",c:") && has(",p:") && has(",i:") && has(",d:") && has(",f:") && !has("I1:"), "psel=1: PID plot fields rc r e c p i d f");
  // complete lines only
  size_t a = Serial.out.find("rc:"); size_t b = Serial.out.find('\n', a);
  std::string line = Serial.out.substr(a, b - a);
  float rc, r, e, c, p, i, d, f;
  int n = sscanf(line.c_str(), "rc:%f,r:%f,e:%f,c:%f,p:%f,i:%f,d:%f,f:%f", &rc, &r, &e, &c, &p, &i, &d, &f);
  printf("  %s\n", line.c_str());
  check(n == 8, "line parses with 8 fields");
  check(fabs(rc - 80.0) < 0.5, "rc = ramped command (%.1f)", rc);
  check(fabs((rc - r) - e) < 0.3, "e = rc - r (%.2f)", e);
  check(fabs(f - (motor[0].s.V0 + motor[0].s.Ke * rc + motor[0].s.ffRI * motor[0].s.R * motor[0].amps()) / motor[0].s.supplyV * 400.0f) < 3.0, "f = feedforward (incl. R*I) in counts (%.1f)", f);
  check(fabs(c - (f + p + i + d)) < 6.0, "c ~ f + p + i + d (%.1f vs %.1f)", c, f + p + i + d);
  send("pscale=10\n"); Serial.out.clear(); runFor(0.3);
  a = Serial.out.find("rc:"); b = Serial.out.find('\n', a);
  float e2, rc2, r2; sscanf(Serial.out.substr(a, b - a).c_str(), "rc:%f,r:%f,e:%f", &rc2, &r2, &e2);
  check(fabs(e2 - 10.0f * (rc2 - r2)) < 1.0, "pscale=10 multiplies e (%.2f vs %.2f)", e2, 10.0f * (rc2 - r2));
  // R*I term is released while the command is coming down
  send("psel=1\n"); send("pscale=1\n"); send("rpm=80\n"); runFor(3.0);
  send("rpmRampDec=70\n"); runFor(0.2); send("rpm=20\n"); runFor(0.05);
  float g1 = motor[0].riGain();
  runFor(0.2); Serial.out.clear(); runFor(0.2);
  a = Serial.out.find("rc:"); b = Serial.out.find('\n', a);
  float rcd, rd, ed, cd, pd, id, dd, fd; sscanf(Serial.out.substr(a, b - a).c_str(), "rc:%f,r:%f,e:%f,c:%f,p:%f,i:%f,d:%f,f:%f", &rcd, &rd, &ed, &cd, &pd, &id, &dd, &fd);
  check(g1 > 0.0f && g1 < 1.0f, "release is slewed, not a step (riGain %.2f 50 ms into the slowdown)", g1);
  check(rcd > 20.5 && fabs(fd - (motor[0].s.V0 + motor[0].s.Ke * rcd) / motor[0].s.supplyV * 400.0f) < 1.5, "slowing: f has no R*I part (rc %.1f, f %.1f)", rcd, fd);
  send("rpmRampDec=140\n"); runFor(0.2);
  // burst mode
  send("rpm=80\n"); runFor(4.0);
  check(motor[0].riGain() > 0.99f, "R*I term fully back after the command settles (%.2f)", motor[0].riGain());
  float rBase = motor[0].rpmEst();
  send("iBurst=8\n"); runFor(0.3); check(has("iBurst = 8 (burst on)"), "iBurst=8 accepted");
  runFor(4.0);
  check(fabs(motor[0].rpmEst() - rBase) < 3.0, "burst mode: same estimate (%.1f vs %.1f rpm)", motor[0].rpmEst(), rBase);
  send("iBurst=99\n"); runFor(0.3); check(iBurst == 32, "iBurst clamps to 32");
  runFor(1.0);
  send("iBurst=0\n"); runFor(0.3); check(iBurst == 1, "iBurst clamps to 1 (off)");
  send("iBurst\n"); runFor(0.3); check(has("iBurst = 1"), "iBurst reads back");
  runFor(2.0);
  check(fabs(motor[0].rpmEst() - rBase) < 3.0, "burst off again: back to the same estimate (%.1f)", motor[0].rpmEst());
  // h: snapshot of the settings
  send("p\n"); runFor(0.3);
  Serial.out.clear(); send("h\n"); runFor(1.0);
  check(has("Kp=0 Ki=0 Kd=0 iForget=0"), "h shows the PID values with only the digits they need");
  check(has("pidRate=0.01") && has("tau=0.1") && has("ffRI=1 riSlew=5") && has("iBurst=1"), "h shows pidRate, tau, ffRI, riSlew, iBurst");
  check(has("rampInc=300 rampDec=900 rpmRampInc=40 rpmRampDec=140"), "h shows the ramps");
  check(has("limitA=20 limitAGain=2.5 iTau=0.01 limitV=24") && has("faultMs=20") && has("psel=") && has("pctSpin=0.3 joyCurve=2 spinCurve=1.5"), "h shows limits, faultMs, psel, joystick values");
  check(!has("\nM2 "), "no M2 lines while M1 and M2 match");
  send("sel=2\n"); send("Kp=0.01\n"); send("sel=b\n");
  Serial.out.clear(); send("h\n"); runFor(1.0);
  check(has("Kp=0 ") && has("\nM2 Kp=0.01"), "h lists a different M2 value after the main block");
  check(Serial.blockEvents == 0, "no print blocked while h prints");
  send("sel=2\n"); send("Kp=0\n"); send("sel=b\n"); send("p\n"); runFor(0.2);
  send("psel=2\n"); Serial.out.clear(); runFor(0.4);
  a = Serial.out.find("rc:"); b = Serial.out.find('\n', a);
  float rcm2 = -1; sscanf(Serial.out.substr(a, b - a).c_str(), "rc:%f", &rcm2);
  check(fabs(rcm2) < 0.5, "psel=2 shows motor 2 (rc %.1f, motor 2 not driven)", rcm2);
  send("psel=7\n"); check(psel == 2, "psel clamps to 0..2");
  send("psel=0\n"); Serial.out.clear(); runFor(0.4);
  check(has("I1:") && !has("rc:"), "psel=0 returns to the existing plot");
  check(Serial.blockEvents == 0, "no print blocked (%d)", (int)Serial.blockEvents);
  printf("\n%s (%d failures)\n", failures ? "FAILED" : "ALL PASSED", failures);
  return failures != 0;
}
