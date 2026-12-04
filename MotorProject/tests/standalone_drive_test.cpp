// Host test: MotorCore.ino as ROLE_STANDALONE with its defaults (drive mode on by default),
// HC-05 joystick on Serial3. M1 = left motor, M2 = right motor.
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

int main() {
  setup(); Serial.blockEvents = 0;      // setup() may block on its start-up prints
  runFor(0.5);
  printf("== defaults: standalone, drive mode on ==\n");
  check(ROLE == ROLE_STANDALONE, "built as ROLE_STANDALONE");
  check(driveMode && sel == SEL_ALL, "starts in drive mode (sel=d)");
  check(has("start in drive mode"), "boot banner says so");
  check(run && has("auto-start: run = 1"), "run is on at power-up (START_RUNNING 1 is the default)");
  Serial.out.clear(); send("sel\n");
  check(has("motor selection = d (drive: L=M1 R=M2)"), "sel shows drive mode for the two motors");
  Serial.out.clear(); send("drive\n");
  check(has("drive on L=0.0 R=0.0"), "drive query works");
  Serial.out.clear(); send("pctSpin\n"); send("joyCurve\n"); send("spinCurve\n"); send("joyDead\n");
  check(has("pctSpin = 0.30") && has("joyCurve = 1.50") && has("spinCurve = 1.20") && has("joyDead = 5.00"), "defaults: pctSpin 0.3, joyCurve 1.5, spinCurve 1.2, dead band 5 percent");
  send("joyDead=0\n");
  joy("JOYSTICK:0,50\n", 0.05);
  check(fabs(rpmTarget[0] - 53.03) < 0.2 && fabs(rpmTarget[1] - 53.03) < 0.2, "default curves: half radius forward = %.1f rpm (53.0: 0.5^1.5 of 150)", rpmTarget[0]);
  joy("JOYSTICK:100,0\n", 0.05);
  check(fabs(rpmTarget[0] - 45.0) < 0.2 && fabs(rpmTarget[1] + 45.0) < 0.2, "default pctSpin: full right = %.1f / %.1f rpm (45 = 0.3 of 150)", rpmTarget[0], rpmTarget[1]);
  joy("JOYSTICK:50,50\n", 0.05);
  check(fabs(rpmTarget[0] - 62.0) < 0.3 && fabs(rpmTarget[1] - 38.7) < 0.3, "default curves: stick (50,50), radius 0.71 = %.1f / %.1f rpm (62.0 / 38.7)", rpmTarget[0], rpmTarget[1]);
  send("pctSpin=0.75\n"); send("joyCurve=2\n"); send("spinCurve=2\n");          // the cases below use 0.75 / 2 / 2

  printf("\n== joystick -> left (M1) / right (M2) ==\n");
  send("joyDead=0\n");
  check(run, "run = 1 (nothing to type)");
  auto LR = [&](const char* what, const char* msg, double eL, double eR) {
    joy(msg, 0.05);
    check(fabs(rpmTarget[0] - eL) < 0.2 && fabs(rpmTarget[1] - eR) < 0.2, "%-30s M1 (left) = %.1f (want %.1f)   M2 (right) = %.1f (want %.1f)", what, rpmTarget[0], eL, rpmTarget[1], eR);
  };
  LR("centre",                 "JOYSTICK:0,0\n",      0, 0);
  LR("full forward",           "JOYSTICK:0,100\n",  150, 150);
  LR("full backward",          "JOYSTICK:0,-100\n",-150,-150);
  LR("full right",             "JOYSTICK:100,0\n",  112.5, -112.5);
  LR("full left",              "JOYSTICK:-100,0\n",-112.5,  112.5);
  LR("half radius forward",    "JOYSTICK:0,50\n",   37.5, 37.5);
  LR("45 deg, half radius",    "JOYSTICK:50,50\n",  70.3125, 42.1875);
  send("joyDead=5\n"); LR("inside the 5% dead band",  "JOYSTICK:3,3\n", 0, 0);
  send("pctSpin=0.5\n"); LR("pctSpin 0.5, full right", "JOYSTICK:100,0\n", 75, -75); send("pctSpin=0.75\n");

  printf("\n== the motors follow, and the failsafe ==\n");
  for (int k = 0; k < 40; k++) joy("JOYSTICK:100,0\n", 0.2);
  check(fabs(spd(0) - 112.5) < 5 && fabs(spd(1) + 112.5) < 5, "spin right for 8 s: M1 = %.0f, M2 = %.0f rpm (want +112 / -112)", spd(0), spd(1));
  g_btState = 0; runFor(0.5);
  check(rpmTarget[0] == 0 && rpmTarget[1] == 0 && run, "phone lost (STATE low): both targets 0, run stays 1");
  g_btState = 1; runFor(0.3); joy("JOYSTICK:0,100\n", 0.05);
  check(rpmTarget[0] == 150 && rpmTarget[1] == 150, "reconnected: the stick drives again");
  Serial.out.clear(); send("joy\n");
  check(has("joy on bt=connected"), "joy shows the link state");

  printf("\n== typed commands and the other selections ==\n");
  send("rpm=40\n");
  check(rpmTarget[0] == 40 && rpmTarget[1] == 40, "typed rpm in drive mode goes to both motors");
  send("sel=1\n");
  check(!driveMode && sel == 1, "sel=1 leaves drive mode");
  send("rpm=0\n"); send("sel=a\n"); send("rpm=0\n"); send("sel=1\n");
  joy("JOYSTICK:0,100\n", 0.05);
  check(rpmTarget[0] == 150 && rpmTarget[1] == 0, "sel=1: the stick's Y drives only M1");
  Serial.out.clear(); send("sel=d\n");
  check(driveMode && has("motor selection = d (drive"), "sel=d returns to drive mode");
  Serial.out.clear(); send("sel=x\n");
  check(has("or d (drive)"), "a bad sel value lists the choices");
  Serial.out.clear(); send("sel=3\n");
  check(has("or d (drive)") && driveMode, "sel=3 does not exist on a standalone board");

  printf("\n== help and prints ==\n");
  Serial.out.clear(); send("h\n"); runFor(1.5);
  check(has("joy=1|0") && has("sel=d joystick drive: L=M1 R=M2") && has("pctSpin= joyCurve="), "h lists the joystick lines (and none are skipped)");
  check(!has("MASTER") && !has("SLAVE"), "no master / slave lines on a standalone board");
  check(Serial.blockEvents == 0, "no print blocked (%ld events)", Serial.blockEvents);

  printf("\n%s (%d failures)\n", failures ? "FAILED" : "ALL PASSED", failures);
  return failures != 0;
}
