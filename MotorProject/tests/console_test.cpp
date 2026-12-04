// Host test: standalone with CONSOLE_BT 1 (second HC-05 on Serial1 takes commands, shows replies, failsafe on STATE drop).
#define CONSOLE_BT 1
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
static bool hasU(const char* s) { return Serial.out.find(s) != std::string::npos; }
static bool hasC(const char* s) { return Serial1.out.find(s) != std::string::npos; }

int main() {
  setup(); Serial.blockEvents = 0; Serial1.blockEvents = 0;
  runFor(0.5);
  printf("== both ports take commands, both show the reply ==\n");
  Serial.out.clear(); Serial1.out.clear();
  Serial1.feed("pctSpin\n"); runFor(0.1);
  check(hasU("pctSpin = 0.30") && hasC("pctSpin = 0.30"), "command on the console port: reply on USB and console");
  Serial.out.clear(); Serial1.out.clear();
  Serial.feed("joyCurve\n"); runFor(0.1);
  check(hasU("joyCurve = 1.50") && hasC("joyCurve = 1.50"), "command on USB: reply on USB and console");
  Serial1.feed("pctSpin=0.8\n"); runFor(0.1);
  Serial.out.clear(); Serial.feed("pctSpin\n"); runFor(0.1);
  check(hasU("pctSpin = 0.80"), "setting typed on the console is in force (0.80)");
  Serial.feed("pctSp"); Serial1.feed("joyDe"); runFor(0.05);
  Serial.feed("in\n"); Serial1.feed("ad\n"); runFor(0.2);
  check(hasU("pctSpin = 0.80") && hasC("joyDead = 5.00"), "half lines on both ports at once do not mix");
  printf("\n== plot and multi-line output reach both ==\n");
  Serial.out.clear(); Serial1.out.clear();
  Serial1.feed("p\n"); runFor(0.5);
  check(hasU("I1:") && hasC("I1:"), "plot line on both");
  Serial1.feed("p\n"); runFor(0.2);
  Serial.out.clear(); Serial1.out.clear();
  Serial.feed("h\n"); runFor(1.0);
  check(Serial.out == Serial1.out && Serial.out.size() > 100, "help text identical on both (%zu bytes)", Serial.out.size());
  printf("\n== console link failsafe ==\n");
  Serial.feed("rpm=40\n"); runFor(0.5);
  check(rpmTarget[0] == 40.0f && run, "target 40 set");
  g_conState = 0; runFor(0.2);
  check(rpmTarget[0] == 40.0f, "STATE low for only 0.2 s: still 40");
  runFor(0.3);
  check(rpmTarget[0] == 0.0f && rpmTarget[1] == 0.0f && run, "STATE low 0.5 s: targets 0, run stays on");
  check(hasU("CONSOLE LOST"), "message on USB");
  Serial.feed("rpm=30\n"); runFor(0.3);
  check(rpmTarget[0] == 30.0f, "typing a new rpm after the loss works");
  g_conState = 1; runFor(0.3); g_conState = 0; runFor(0.5);
  check(rpmTarget[0] == 0.0f, "second drop stops again");
  printf("\n== driver fault debounce (faultMs) ==\n");
  Serial.feed("r\n"); runFor(0.2);
  Serial.out.clear(); Serial.feed("faultMs\n"); runFor(0.1);
  check(hasU("faultMs = 20"), "default faultMs = 20");
  Serial.feed("faultMs=0\n"); runFor(0.1);
  Serial.feed("rpm=30\n"); runFor(0.3); g_conState = 1;
  g_plant[0].fault = true; runFor(0.01); g_plant[0].fault = false; runFor(0.1);
  check(faultLatched, "faultMs 0: a 10 ms FLT blip latches");
  Serial.feed("r\n"); runFor(0.2);
  Serial.feed("faultMs=20\n"); runFor(0.1);
  Serial.feed("\n"); runFor(0.1);
  Serial.out.clear(); Serial.feed("faultMs\n"); runFor(0.1);
  check(hasU("faultMs = 20"), "faultMs=20 accepted");
  g_plant[0].fault = true; runFor(0.01); g_plant[0].fault = false; runFor(0.1);
  check(!faultLatched, "faultMs 20: a 10 ms FLT blip is ridden through");
  g_plant[0].fault = true; runFor(0.05);
  check(faultLatched, "FLT low for 50 ms latches");
  g_plant[0].fault = false;
  printf("\n== fault cause report ==\n");
  Serial.feed("r\n"); runFor(0.2); Serial.feed("\n"); runFor(0.1);
  Serial.out.clear(); Serial.feed("faultMs=0\n"); runFor(0.1);
  Serial.feed("rpm=30\n"); runFor(0.5);
  g_plant[0].fault = true; runFor(0.6); g_plant[0].fault = false;
  check(hasU("cause: DRIVER FLT M1 low") && hasU("If ") && hasU("raw pk ") && hasU("cmd ") && hasU("lim "), "driver FLT: cause + current + command lines printed");
  Serial.feed("r\n"); runFor(0.2); Serial.out.clear();
  Serial.feed("fault\n"); runFor(0.6);
  check(hasU("cause: DRIVER FLT M1") && hasU("raw pk "), "'fault' prints the last report again");
  Serial.feed("r\n"); runFor(0.2); Serial.feed("sel=b\n"); runFor(0.1);
  g_plant[0].R = 0.65; Serial.feed("limitV=24\n"); runFor(0.1);
  Serial.feed("limitA=40\n"); runFor(0.1); Serial.feed("trip=25\n"); runFor(0.1); Serial.feed("tripT=0.25\n"); runFor(0.1);
  Serial.feed("\n"); runFor(0.1);
  Serial.feed("rpm=100\n"); runFor(1.0);
  g_plant[0].locked = true;
  Serial.out.clear(); runFor(3.0);
  check(faultLatched && faultOC, "software trip latched on a stall");
  check(hasU("cause: SOFTWARE TRIP") && hasU("raw pk "), "trip report says SOFTWARE TRIP");
  printf("\n== FAULT line printed once ==\n");
  Serial.feed("r\n"); runFor(0.2); Serial.feed("sel=b\n"); runFor(0.1); Serial.feed("faultMs=0\n"); runFor(0.1);
  Serial.feed("\n"); runFor(0.1);
  Serial.out.clear(); g_plant[0].fault = true; runFor(0.01); g_plant[0].fault = false; runFor(2.0);
  { size_t n = 0, pos = 0; while ((pos = Serial.out.find("FAULT M1", pos)) != std::string::npos) { n++; pos++; }
    check(n == 1 && faultLatched, "FAULT M1 line printed %zu time(s) in 2 s of fault", n); }
  printf("\n== rpmRampInc / rpmRampDec ==\n");
  Serial.feed("r\n"); runFor(0.2); g_plant[0].locked = false;
  Serial.feed("rpmRampInc=100\n"); runFor(0.1); Serial.feed("rpmRampDec=400\n"); runFor(0.1);
  Serial.out.clear(); Serial.feed("rpmRamp\n"); runFor(0.1);
  check(hasU("rpmRamp inc 100/100 dec 400/400"), "rpmRamp shows inc and dec");
  Serial.feed("limitV=24\n"); runFor(0.1); Serial.feed("rpm=0\n"); runFor(0.1); Serial.feed("\n"); runFor(0.3);
  Serial.feed("rpm=80\n"); runFor(0.5);
  check(fabs(motor[0].rpmCmd() - 45.0) < 8, "away from zero at Inc 100: %.1f rpm about 0.45 s after the command (45)", motor[0].rpmCmd());
  runFor(1.0);
  check(fabs(motor[0].rpmCmd() - 80.0) < 0.5, "reaches 80");
  Serial.feed("rpm=40\n"); runFor(0.05);
  check(80.0 - motor[0].rpmCmd() > 8 && 80.0 - motor[0].rpmCmd() < 30, "down toward zero at Dec 400 (about 400 rpm/s): %.1f rpm 0.05 s after the command", motor[0].rpmCmd());
  runFor(0.5);
  Serial.feed("rpm=0\n"); runFor(0.25);
  check(fabs(motor[0].rpmCmd()) < 0.5, "40 to 0 at Dec 400 done within 0.25 s: %.1f", motor[0].rpmCmd());
  Serial.feed("rpm=60\n"); runFor(0.8); Serial.feed("rpm=-60\n"); runFor(0.25);
  check(motor[0].rpmCmd() < 0.0f && motor[0].rpmCmd() > -20.0f, "reversal: 60 down through 0 at Dec, then away at Inc: %.1f", motor[0].rpmCmd());
  runFor(0.8);
  check(fabs(motor[0].rpmCmd() + 60.0) < 0.5, "reaches -60");
  Serial.feed("rpm=0\n"); runFor(0.2);
  check(fabs(motor[0].rpmCmd()) < 0.5, "-60 to 0 at Dec: %.1f", motor[0].rpmCmd());
  printf("\n== output ramp rampInc / rampDec ==\n");
  Serial.feed("rpm=0\n"); runFor(2.0);
  Serial.feed("rpmRamp=100000\n"); runFor(0.1); Serial.feed("rampInc=200\n"); runFor(0.1); Serial.feed("rampDec=800\n"); runFor(0.1);
  Serial.out.clear(); Serial.feed("ramp\n"); runFor(0.1);
  check(hasU("ramp inc 200/200 dec 800/800"), "ramp shows inc and dec");
  Serial.feed("rpm=100\n"); runFor(0.4);
  check(abs(motor[0].cmd()) > 40 && abs(motor[0].cmd()) < 90, "away from zero at 200 counts/s: %d counts after about 0.35 s", motor[0].cmd());
  runFor(2.0);
  int top = abs(motor[0].cmd());
  Serial.feed("rpm=0\n"); runFor(0.15);
  check(abs(motor[0].cmd()) < top - 60 && abs(motor[0].cmd()) > 0, "toward zero at 800 counts/s: %d from %d after 0.15 s", motor[0].cmd(), top);
  runFor(1.0);
  check(motor[0].cmd() == 0, "back to zero");
  Serial.feed("ramp=312\n"); runFor(0.1);
  printf("\n== never blocked ==\n");
  check(Serial.blockEvents == 0 && Serial1.blockEvents == 0, "no print blocked (%ld / %ld)", Serial.blockEvents, Serial1.blockEvents);
  printf("\n%s (%d failures)\n", failures ? "FAILED" : "ALL PASSED", failures);
  return failures != 0;
}
