// Host test with the user's REAL defaults: rpmMax 100, limitV 12 V, limitA 6 A, pctSpin 0.3, joyCurve 1.5, spinCurve 1.2,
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
  printf("== the real defaults ==\n");
  Serial.out.clear(); send("limitV\n"); send("limitA\n"); send("pctSpin\n");
  check(has("limitV: M1=24.0") && has("limitA: M1=20.0") && has("pctSpin = 0.30"), "limitV 24 V (no cap), limitA 20 A, pctSpin 0.3");
  check(run && driveMode, "run on and drive mode at power-up");
  send("joyDead=5\n");

  printf("\n== full stick with the shipped defaults (no voltage cap) ==\n");
  hold("JOYSTICK:0,100\n", 12.0);
  double top = spd(0);
  check(fabs(top - motor[0].s.rpmMax) < 6 && fabs(spd(1) - motor[0].s.rpmMax) < 6, "full forward reaches rpmMax: %.0f / %.0f rpm", spd(0), spd(1));
  check(motor[0].cmd() < 400, "command below full scale: %d of 400 counts", motor[0].cmd());
  check(!faultLatched && run, "no fault, run stays 1");
  joy("JOYSTICK:0,0\n", 0.05);
  runFor(4.0);
  check(fabs(spd(0)) < 3 && fabs(spd(1)) < 3, "stick released at full speed: stopped within 4 s (%.1f rpm), no wind-up run-on", spd(0));
  hold("JOYSTICK:0,-100\n", 12.0);
  check(fabs(spd(0) + motor[0].s.rpmMax) < 6, "full backward: %.0f rpm", spd(0));
  joy("JOYSTICK:0,0\n", 0.05); runFor(4.0);

  printf("\n== typing limitV=12 brings the 12 V cap back ==\n");
  send("limitV=12\n");
  hold("JOYSTICK:0,100\n", 12.0);
  double cap12 = (12.0 - motor[0].s.V0) / motor[0].s.Ke;
  check(fabs(spd(0) - cap12) < 6, "limitV=12: full forward only reaches %.0f rpm (the cap)", spd(0));
  hold("JOYSTICK:0,0\n", 4.0);

  printf("\n== what still reaches its target ==\n");
  hold("JOYSTICK:0,50\n", 10.0);
  double rm = motor[0].s.rpmMax, half = rm * pow(0.5, joyCurve), spin = rm * 0.3;
  check(fabs(spd(0) - half) < 10 && fabs(spd(1) - half) < 10, "half stick forward, PID off (feedforward only), within 10 rpm: %.0f / %.0f rpm (target %.1f)", spd(0), spd(1), half);
  hold("JOYSTICK:100,0\n", 10.0);
  check(fabs(spd(0) - spin) < 5 && fabs(spd(1) + spin) < 5, "full right spin: %.0f / %.0f rpm (target +-%.0f)", spd(0), spd(1), spin);
  hold("JOYSTICK:0,0\n", 4.0);

  printf("\n== typing a higher cap and limit still works ==\n");
  send("limitV=24\n"); send("limitA=15\n");
  hold("JOYSTICK:0,100\n", 12.0);
  check(fabs(spd(0) - rm) < 6, "limitV=24: full forward reaches %.0f rpm (rpmMax %.0f)", spd(0), rm);
  hold("JOYSTICK:0,0\n", 4.0);
  check(Serial.blockEvents == 0, "no print blocked (%ld events)", Serial.blockEvents);

  printf("\n%s (%d failures)\n", failures ? "FAILED" : "ALL PASSED", failures);
  return failures != 0;
}
