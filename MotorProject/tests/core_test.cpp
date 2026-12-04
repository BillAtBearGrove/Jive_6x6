// Host test for MotorCore.ino: simulated clock, G2 driver and motors.
#include <vector>
#include <random>
#include <string>
#include <stdarg.h>
#include <stdio.h>
#include "Arduino.h"
#include "DualG2HighPowerMotorShield.h"

unsigned long g_us = 0;
unsigned long millis() { return g_us / 1000UL; }
unsigned long micros() { return g_us; }
FakeSerial Serial, Serial3;
Plant g_plant[2];
bool g_driversEnabled = false;

// your ORIGINAL PID class, compiled under another name in orig_wrap.cpp
void orig_init(float Kp, float Ki, float Kd, float iF, float rl);
float orig_calc(float e, float ff);

#define START_RUNNING 0          // these tests start from "stopped"; the default (1) is tested in autostart_test / standalone_drive_test
#include "MotorCore.ino"

static int failures = 0;
static void check(bool ok, const char* fmt, ...) {
  char buf[200];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  printf("  %-72s %s\n", buf, ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

struct Sample { unsigned long t; int v; };
static std::vector<Sample> log0, log1;
static void trackCmd() {
  static int last0 = 0, last1 = 0;
  if (motor[0].cmd() != last0) { last0 = motor[0].cmd(); log0.push_back({g_us, last0}); }
  if (motor[1].cmd() != last1) { last1 = motor[1].cmd(); log1.push_back({g_us, last1}); }
}
// Independent reference: the same 1.6 s current filter run from the plant's TRUE current,
// sampled every 2 ms, so the sketch's measurement chain (integer mA -> amps -> filter) can be checked.
static double refAmps = -1;
static unsigned long nextRef = 0;
static bool ripOn = false;
static double wMin = 1e9, wMax = -1e9;
static int cMin = 100000, cMax = -100000;

static void runFor(double sec) {
  unsigned long end = g_us + (unsigned long)(sec * 1e6);
  while ((long)(end - g_us) > 0) {
    loop(); g_us += 4; trackCmd();
    if ((long)(g_us - nextRef) >= 0) {
      nextRef = g_us + 2000;
      g_plant[0].advance(g_us);
      double c = g_plant[0].current();
      refAmps = (refAmps < 0) ? c : refAmps + (c - refAmps) * (0.002 / (1.6 + 0.002));
      if (ripOn) { wMin = min(wMin, g_plant[0].w); wMax = max(wMax, g_plant[0].w); }
    }
    if (ripOn) { cMin = min(cMin, motor[0].cmd()); cMax = max(cMax, motor[0].cmd()); }
  }
}
static void send(const char* s) { Serial.feed(s); runFor(0.05); }     // slice 2 reads it within 10 ms
static double w(int i) { g_plant[i].advance(g_us); return g_plant[i].w; }
static bool contains(const char* s) { return Serial.out.find(s) != std::string::npos; }

// first time the logged command reaches >= level (up) or <= level (down)
static double firstReach(const std::vector<Sample>& lg, int level, bool up) {
  for (auto& s : lg) if (up ? s.v >= level : s.v <= level) return s.t * 1e-6;
  return -1;
}

static void testPidEquivalence() {
  printf("== 1. PID port gives bit-identical output to your original class ==\n");
  const float periodsMs[2] = {10.0f, 2.0f};
  for (int p = 0; p < 2; p++) {
    g_us = 100000000UL;
    PID np;
    np.setLimits(-1, 1); np.setConstants(0.1f, 0.1f, 0.4f, 0.005f); np.setRateLimit(0.001f); np.reset();
    orig_init(0.1f, 0.1f, 0.4f, 0.005f, 0.001f);
    std::mt19937 rng(1);
    std::uniform_real_distribution<float> de(-100.f, 100.f), df(-0.6f, 0.6f);
    long mismatches = 0;
    for (int k = 0; k < 5000; k++) {
      g_us += (unsigned long)(periodsMs[p] * 1000.0f);
      float e = de(rng), ff = df(rng);
      float a = orig_calc(e, ff);
      float b = np.calc(e, ff, periodsMs[p]);
      if (a != b) mismatches++;
    }
    check(mismatches == 0, "5000 random inputs at %.0f ms steps: %ld mismatches", periodsMs[p], mismatches);
  }
  g_us = 0;
  g_plant[0].last = g_plant[1].last = 0;
}

int main() {
  testPidEquivalence();

  printf("\n== 2. start-up ==\n");
  setup();
  Serial.out.clear(); Serial.blockedUs = 0; Serial.blockEvents = 0;
  check(g_driversEnabled && !faultLatched && !run, "setup done, drivers enabled, not running");

  printf("\n== 3. both motors running: M1 +100 rpm, M2 -60 rpm ==\n");
  send("sel=b\n"); send("rpm=100\n"); send("sel=2\n"); send("rpm=-60\n"); send("sel=b\n");
  check(rpmTarget[0] == 100.0f && rpmTarget[1] == -60.0f, "targets set per motor with sel=");
  log0.clear(); log1.clear();
  send("\n");
  runFor(18.0);
  ripOn = true; runFor(2.0); ripOn = false;           // measure steady-state ripple over the last 2 s
  double w0 = w(0), w1 = w(1);
  printf("  (info) steady-state ripple on M1: speed %.2f..%.2f rpm, command %d..%d counts\n", wMin, wMax, cMin, cMax);
  check(fabs(w0 - 100.0) < 2.5, "M1 actual speed %.2f rpm (target 100)", w0);
  check(fabs(w1 + 60.0) < 2.5, "M2 actual speed %.2f rpm (target -60)", w1);
  check(fabs(motor[0].rpmEst() - w0) < 3.0, "M1 estimate %.2f vs actual %.2f rpm", motor[0].rpmEst(), w0);
  check(motor[0].amps() > 0.2 && fabs(motor[0].amps() - refAmps) < 0.03,
        "filtered current %.3f A vs independent reference %.3f A (float /1000 works)", motor[0].amps(), refAmps);
  double t1 = firstReach(log0, 50, true), t2 = firstReach(log0, 150, true);
  double slope = 100.0 / (t2 - t1);
  check(slope > 312.5 * 0.85 && slope < 312.5 * 1.15, "output ramp up: %.1f counts/s (setting 312.5)", slope);
  int maxStep = 0;
  for (size_t k = 1; k < log0.size(); k++) maxStep = max(maxStep, abs(log0[k].v - log0[k - 1].v));
  check(maxStep <= 4, "largest change in one 10 ms step: %d counts (limit 3.125, rounded)", maxStep);

  printf("\n== 4. task timing: 't', then 3 s of quiet running, then read the stats ==\n");
  Serial.out.clear(); send("t\n"); runFor(0.3);
  runFor(3.0);
  printf("  fast late %lu run %lu over %lu | medium late %lu run %lu over %lu | slow late %lu run %lu over %lu (us)\n",
         (unsigned long)sched.maxLateUs(idFast), (unsigned long)sched.maxRunUs(idFast), (unsigned long)sched.overrunCount(idFast),
         (unsigned long)sched.maxLateUs(idMedium), (unsigned long)sched.maxRunUs(idMedium), (unsigned long)sched.overrunCount(idMedium),
         (unsigned long)sched.maxLateUs(idSlow), (unsigned long)sched.maxRunUs(idSlow), (unsigned long)sched.overrunCount(idSlow));
  check(sched.maxRunUs(idMedium) < 1000, "medium task max run %lu us after a quiet period (should be small)", (unsigned long)sched.maxRunUs(idMedium));
  check(sched.overrunCount(idFast) == 0 && sched.overrunCount(idMedium) == 0 && sched.overrunCount(idSlow) == 0,
        "no overruns in any task during the quiet period");
  check(sched.maxLateUs(idFast) < 1500, "fast task max late %lu us after a quiet period", (unsigned long)sched.maxLateUs(idFast));
  Serial.out.clear(); send("t\n"); runFor(0.3);
  printf("  what 't' prints now:\n"); printf("%s", Serial.out.c_str());

  printf("\n== 5. reverse M1 from +100 to -100 rpm ==\n");
  send("sel=1\n");
  log0.clear();
  unsigned long tRev = g_us;
  send("rpm=-100\n");
  runFor(10.0);
  int flips = 0; bool sawZero = false; unsigned long tZero = 0;
  for (size_t k = 0; k < log0.size(); k++) {
    if (log0[k].v == 0 && !sawZero) { sawZero = true; tZero = log0[k].t; }
    if (k > 0 && ((log0[k - 1].v > 0 && log0[k].v < 0) || (log0[k - 1].v < 0 && log0[k].v > 0))) flips++;
  }
  check(flips == 0, "command never jumps from one sign to the other (%d jumps)", flips);
  check(sawZero, "command passes through exactly 0");
  double dtZero = (tZero - tRev) * 1e-6;
  check(dtZero > 0.55 && dtZero < 0.85, "controlled ramp to zero took %.2f s (about 208 counts / 312.5)", dtZero);
  check(fabs(w(0) + 100.0) < 2.5, "M1 now at %.2f rpm (target -100)", w(0));
  check(fabs(w(1) + 60.0) < 2.5, "M2 unaffected: %.2f rpm (target -60)", w(1));

  printf("\n== 6. stop (toggle run off) ==\n");
  send("sel=b\n");
  log0.clear();
  send("\n");
  runFor(5.0);
  check(!run && motor[0].cmd() == 0 && motor[1].cmd() == 0, "both commands ramped to 0");
  double s1 = firstReach(log0, -150, true), s2 = firstReach(log0, -50, true);
  double sslope = 100.0 / (s2 - s1);
  check(sslope > 312.5 * 0.85 && sslope < 312.5 * 1.15, "shutdown ramp: %.1f counts/s (same setting as running)", sslope);
  check(fabs(w(0)) < 1.0 && fabs(w(1)) < 1.0, "motors stopped (%.2f, %.2f rpm)", w(0), w(1));

  printf("\n== 7. fault handling ==\n");
  send("\n");
  runFor(3.0);
  check(motor[0].cmd() != 0 && g_driversEnabled, "running again before the fault");
  send("faultMs=0\n");                      // the sketch default is 20 ms; this test times an immediate latch
  unsigned long t0 = g_us;
  g_plant[0].fault = true;
  while (!faultLatched && (g_us - t0) < 20000UL) { loop(); g_us += 4; trackCmd(); }
  unsigned long lat = g_us - t0;
  check(faultLatched && lat <= 2500, "fault latched %lu us after it appeared (fast period 2000 us)", lat);
  g_plant[0].advance(g_us); g_plant[1].advance(g_us);
  check(!g_driversEnabled && g_plant[0].V == 0.0 && g_plant[1].V == 0.0, "drivers disabled, both motors at 0 V");
  check(!run && motor[0].cmd() == 0 && motor[1].cmd() == 0, "commands cleared, run off");
  Serial.out.clear();
  send("\n");
  runFor(1.0);
  check(contains("fault latched") && !run && g_plant[0].V == 0.0, "<enter> refused while latched");
  Serial.out.clear();
  send("r\n");
  check(contains("fault still present") && faultLatched, "r refused while the fault is still present");
  g_plant[0].fault = false;
  Serial.out.clear();
  send("r\n");
  check(!faultLatched && g_driversEnabled && !run && contains("cleared"), "r clears it once the fault is gone");
  send("\n");
  runFor(5.0);
  check(motor[0].cmd() != 0 && fabs(w(1) + 60.0) < 3.0, "runs normally again after clearing (M2 at %.1f rpm)", w(1));

  printf("\n== 8. commands ==\n");
  send("\n");                       // stop first
  runFor(2.0);
  send("sel=2\n"); send("Kp=0.25\n");
  check(fabs(motor[1].s.Kp - 0.25f) < 1e-6 && fabs(motor[0].s.Kp - 0.1f) < 1e-6, "Kp=0.25 with sel=2 changes only M2");
  send("sel=b\n"); send("Kd=500\n");
  check(motor[0].s.Kd == 100.0f && motor[1].s.Kd == 100.0f, "Kd=500 limited to 100 on both");
  Serial.out.clear(); send("foo=1\n");
  check(contains("Unknown variable"), "unknown variable reported");
  Serial.out.clear(); send("m\n"); runFor(0.1);
  check(contains("M1 t=") && contains("M2 t="), "m prints both motors");
  Serial.out.clear(); send("?\n"); runFor(0.2);
  check(contains("tau=") && contains("iBurst=") && contains("riSlew=") && contains("psel=0|1|2"), "h prints the help lines");
  send("ramp=100\n");
  check(motor[0].s.rampIncCountsPerSec == 100.0f && motor[1].s.rampDecCountsPerSec == 100.0f, "ramp= sets Inc and Dec counts per second");
  Serial.out.clear(); send("p\n"); runFor(0.5);
  size_t plots = 0; for (size_t pos = 0; (pos = Serial.out.find("I1:", pos)) != std::string::npos; pos++) plots++;
  check(plotOn && plots >= 4 && plots <= 6, "plot prints every 100 ms (%zu lines in 0.55 s)", plots);
  send("p\n");
  // stress: plotting on while m, t and h print one after another
  runFor(0.2); Serial.out.clear();                   // let a plot line still in flight finish first
  send("p\n"); send("m\n"); send("t\n"); send("h\n"); runFor(1.5); send("p\n"); runFor(0.15);
  check(printJob == JOB_NONE && !plotOn, "queued m, t, h all finished with plotting on");
  {
    // every line that contains a plot field must be one complete, well-formed plot line
    size_t good = 0, bad = 0, mixed = 0;
    size_t s = 0;
    while (s < Serial.out.size()) {
      size_t e = Serial.out.find('\n', s);
      if (e == std::string::npos) break;
      std::string ln = Serial.out.substr(s, e - s);
      s = e + 1;
      if (ln.find("I1:") != std::string::npos || ln.find(",c2:") != std::string::npos) {
        float a, b, c, d, e1, e2; int x, y;
        if (sscanf(ln.c_str(), "I1:%f,I2:%f,r1:%f,r2:%f,c1:%d,c2:%d,f1:%f,f2:%f", &a, &b, &c, &d, &x, &y, &e1, &e2) == 8 && ln.rfind("I1:") == 0) good++;
        else if (ln.find("M1 t=") != std::string::npos || ln.find("late") != std::string::npos) mixed++;
        else bad++;
      }
    }
    check(good >= 5 && bad == 0 && mixed == 0, "plot lines intact beside m/t/h output (%zu good, %zu broken, %zu mixed)", good, bad, mixed);
    printf("  slow-task slice max run %lu us\n", (unsigned long)sched.maxRunUs(idSlow));
  }

  printf("\n== 8b. burst of direction changes typed fast, plotting on ==\n");
  {
    long b0 = Serial.blockEvents;
    sched.resetStats();
    send("sel=b\n"); send("p\n"); runFor(0.3);
    Serial.feed("rpm=75\nrpm=-75\nrpm=75\nrpm=-75\nrpm=75\nrpm=-75\n");
    runFor(1.0);
    send("p\n"); runFor(0.2);
    check(Serial.blockEvents == b0, "no print blocked during the command burst (%ld events)", Serial.blockEvents - b0);
    check(sched.maxLateUs(idFast) < 1500, "fast task start lateness stays under 1.5 ms (%lu us)", (unsigned long)sched.maxLateUs(idFast));
    check(contains("rpm target = -75.0") && rpmTarget[0] == -75.0f, "all burst commands were still executed");
  }

  printf("\n== 8c. current limiter, torque limit, budget and overcurrent trip ==\n");
  {
    g_plant[0].R = 0.65;                              // stall at 24 V is then about 35 A
    send("sel=b\n"); send("limitA=15\n"); send("limitAGain=0.5\n"); send("trip=25\n"); send("tripT=0.25\n");
    send("ramp=312.5\n"); send("rpmRamp=6250\n"); send("iTau=0.03\n");
    if (run) send("\n");
    runFor(2.0);

    // (a) normal running: limiter stays out of the way
    send("rpm=75\n"); send("\n"); runFor(4.0);
    check(motor[0].limitFrac() == 1.0f && !motor[0].tripped(), "normal running at 75 rpm: limiter not engaged (lim %.2f, %.2f A)", motor[0].limitFrac(), motor[0].ampsFast());

    // (b) sudden stall while running fast, limit 15 A
    send("rpm=140\n"); runFor(5.0);
    double peak = 0, sum = 0, overS = 0; int cnt = 0;
    g_plant[0].locked = true;
    for (int k = 0; k < 150; k++) {
      runFor(0.01); double a = motor[0].ampsFast();
      if (a > peak) peak = a;
      if (a > 25.0) overS += 0.01;
      if (k >= 120) { sum += a; cnt++; }
    }
    check(!faultLatched, "stall at 140 rpm did not trip (limit works first)");
    check(fabs(sum / cnt - 15.0) < 1.5, "stalled current settles at the 15 A limit (%.2f A), peak %.1f A", sum / cnt, peak);
    check(overS < 0.1, "time above the 25 A trip level is short: %.0f ms (peak %.1f A filtered)", overS * 1000, peak);
    check(motor[0].limitFrac() < 0.8f, "output limit is pulled down in the stall (lim %.2f)", motor[0].limitFrac());
    check(motor[1].limitFrac() == 1.0f, "motor 2 unaffected");

    // (c) release: limiter recovers, speed comes back
    g_plant[0].locked = false; runFor(1.0);
    check(motor[0].limitFrac() > 0.95f, "after release the limiter recovers within 1 s (lim %.2f)", motor[0].limitFrac());
    printf("  (info) speed after release, slow filter tau=1.6 s:");
    { double prev = 1.0; double mk[4] = {2.0, 4.0, 8.0, 12.0};
      for (int m = 0; m < 4; m++) { runFor(mk[m] - prev); prev = mk[m]; printf("  %2.0fs: %5.1f", mk[m], w(0)); } printf(" rpm (target 140)\n"); }

    // (d) torque limit for testing: 3 A
    send("limitA=3\n"); g_plant[0].locked = true; runFor(2.0);
    check(fabs(motor[0].ampsFast() - 3.0) < 0.5, "limitA=3 holds a stall at 3 A (%.2f A)", motor[0].ampsFast());
    g_plant[0].locked = false; send("limitA=15\n"); runFor(3.0);

    // (e) budget from the master lowers the limit, and lifting it restores it
    motor[0].setBudgetLimit(8.0f); g_plant[0].locked = true; runFor(2.0);
    check(fabs(motor[0].ampsFast() - 8.0) < 0.8, "master budget 8 A beats the 15 A setting (%.2f A)", motor[0].ampsFast());
    motor[0].setBudgetLimit(1000.0f); runFor(2.0);
    check(fabs(motor[0].ampsFast() - 15.0) < 1.5, "budget removed: back to the 15 A limit (%.2f A)", motor[0].ampsFast());
    g_plant[0].locked = false; runFor(3.0);

    // (f) trip is independent: with the limit above the trip level, a stall trips
    send("limitA=40\n"); send("trip=25\n"); send("tripT=0.25\n");
    Serial.out.clear();                              // the FAULT line is printed once, so keep everything from the stall on
    g_plant[0].locked = true;
    unsigned long t0 = g_us; int guard = 0;
    while (!faultLatched && guard++ < 300) runFor(0.01);
    double tripS = (g_us - t0) * 1e-6;
    check(faultLatched && faultOC && faultM1 && !faultM2, "overcurrent trip latched, M1 only");
    check(tripS > 0.25 && tripS < 0.7, "trip came after the 0.25 s timer, %.2f s after the stall", tripS);
    check(!g_driversEnabled && motor[0].cmd() == 0 && motor[1].cmd() == 0, "drivers disabled and both motors stopped");
    runFor(0.3);
    check(contains("FAULT OVERCURRENT M1"), "fault message says OVERCURRENT M1");
    send("\n"); check(!run, "<enter> refused while latched");
    send("r\n"); check(faultLatched == false && g_driversEnabled, "r clears the trip and re-enables the drivers");
    g_plant[0].locked = false;

    // (g) a short surge above the trip level does not trip
    send("limitA=40\n"); runFor(1.0);
    send("rpm=100\n"); send("\n"); runFor(3.0);
    g_plant[0].locked = true; runFor(0.15); g_plant[0].locked = false; runFor(1.0);
    check(!faultLatched, "a 150 ms overload below the 0.25 s timer does not trip");
    if (run) send("\n");
    runFor(3.0);
    send("limitA=15\n"); g_plant[0].R = 1.12;
  }

  printf("\n== 8d. (info) speed overshoot after a stall is released, by slow-filter tau (140 rpm, 15 A limit) ==\n");
  {
    g_plant[0].R = 0.65;
    const float taus[4] = {1.6f, 0.5f, 0.2f, 0.05f};
    for (int k = 0; k < 4; k++) {
      send("sel=b\n"); char l[32]; snprintf(l, sizeof(l), "tau=%.2f\n", taus[k]); send(l);
      send("limitA=15\n"); send("trip=40\n"); send("tripT=5\n"); send("rpm=140\n");
      if (!run) send("\n");
      runFor(6.0);
      g_plant[0].locked = true; runFor(1.0); g_plant[0].locked = false;
      double pk = 0, t95 = -1;
      for (int m = 0; m < 1200; m++) {            // 12 s in 10 ms steps
        runFor(0.01); double ww = w(0);
        if (ww > pk) pk = ww;
        if (t95 < 0 && m > 100 && fabs(ww - 140.0) < 7.0) t95 = (m + 1) * 0.01;   // within 5 % and, from here on, we just log the first entry
      }
      printf("  tau=%.2f s:  peak speed %5.1f rpm   first within 5%% of target at %4.1f s   speed at 12 s %5.1f\n", taus[k], pk, t95, w(0));
      send("\n"); runFor(4.0);
    }
    send("tau=1.6\n"); send("trip=25\n"); send("tripT=0.25\n"); g_plant[0].R = 1.12;
  }

  printf("\n== 8e. PID is reset as soon as the speed command is zero ==\n");
  {
    send("sel=b\n"); send("limitA=15\n"); send("ramp=312.5\n"); send("rpm=100\n");
    if (!run) send("\n");
    runFor(5.0);
    check(motor[0].pidOut() != 0.0f, "running: PID output is live (%.3f)", motor[0].pidOut());
    send("\n");                                   // stop: speed command ramps to 0, output ramps down slowly
    runFor(0.5);
    check(motor[0].rpmCmd() == 0.0f && motor[0].cmd() != 0, "speed command is 0 but the output is still ramping down (cmd %d)", motor[0].cmd());
    check(motor[0].pidOut() == 0.0f, "PID output cleared while the output ramps down");
    runFor(3.0);
    check(motor[0].cmd() == 0, "output reached 0");
  }

  printf("\n== 8f. PID is also reset whenever the output command is zero (reversal, start) ==\n");
  {
    send("sel=b\n"); send("ramp=312.5\n"); send("rpm=100\n");
    if (!run) send("\n");
    runFor(6.0);
    send("rpm=-100\n");
    int prevCmd = motor[0].cmd(); int zeroSteps = 0; float worst = 0, liveMax = 0;
    for (int k = 0; k < 600; k++) {
      runFor(0.01);
      if (prevCmd == 0) { zeroSteps++; if (fabsf(motor[0].pidOut()) > worst) worst = fabsf(motor[0].pidOut()); }
      else if (fabsf(motor[0].pidOut()) > liveMax) liveMax = fabsf(motor[0].pidOut());
      prevCmd = motor[0].cmd();
    }
    check(zeroSteps >= 1, "reversal passed through output 0 (%d step(s))", zeroSteps);
    check(worst <= 0.0101f, "PID restarted from zero at the crossing (|pid| %.4f, one rate-limit step = 0.01)", worst);
    check(liveMax > 0.3f && fabs(w(0) + 100.0) < 4.0, "and reached the new direction normally (%.0f rpm)", w(0));
    send("\n"); runFor(4.0);
  }

  printf("\n== 8g. a setting's name typed alone shows its value ==\n");
  {
    send("sel=1\n"); send("Kp=0.2\n"); send("sel=2\n"); send("Kp=0.35\n"); send("limitA=12\n"); send("sel=b\n"); send("rpm=60\n");
    Serial.out.clear(); send("Kp\n");
    check(contains("Kp: M1=0.20000 M2=0.35000"), "Kp alone shows both motors");
    Serial.out.clear(); send("limitA\n");
    check(contains("limitA: M1=15.00000 M2=12.00000"), "limit alone shows both motors");
    Serial.out.clear(); send("rpmRampInc\n");
    check(contains("rpmRampInc: M1=6250.00000 M2=6250.00000"), "rpmRampInc (longest line) shows both motors");
    Serial.out.clear(); send("rpm\n");
    check(contains("rpm target: M1=60.0 M2=60.0"), "rpm alone shows the targets");
    Serial.out.clear(); send("sel\n");
    check(contains("motor selection = 1+2"), "sel alone shows the selection");
    Serial.out.clear(); send("bogus\n");
    check(contains("Unknown command"), "an unknown name is still reported");
    Serial.out.clear(); send("Kp=0.1\n");
    check(contains("Kp = 0.10000 on motor 1+2"), "setting still works and echoes the value");
    send("limitA=15\n");
  }

  printf("\n== 8h. limitV: output voltage cap ==\n");
  {
    send("sel=b\n"); send("limitA=15\n"); send("trip=40\n"); send("tripT=5\n"); send("ramp=312.5\n");
    send("rpm=140\n"); if (!run) send("\n"); runFor(6.0);
    int uncapped = motor[0].cmd();
    check(uncapped > 200, "no cap by default: the command is free to rise (%d counts at 140 rpm)", uncapped);
    send("limitV=6\n"); runFor(4.0);
    check(motor[0].cmd() == 100 && motor[1].cmd() == 100, "limitV=6 caps the command at 6/24 of full scale = 100 counts (%d, %d)", motor[0].cmd(), motor[1].cmd());
    int mx = 0; for (int k = 0; k < 200; k++) { runFor(0.01); if (abs(motor[0].cmd()) > mx) mx = abs(motor[0].cmd()); }
    check(mx <= 100, "and it never exceeds it (max %d)", mx);
    Serial.out.clear(); send("limitV\n");
    check(contains("limitV: M1=6.00000 M2=6.00000"), "limitV alone shows the value");
    send("rpm=-140\n"); runFor(8.0);
    check(motor[0].cmd() == -100, "same cap in the reverse direction (%d)", motor[0].cmd());
    send("sel=2\n"); send("limitV=12\n"); send("sel=b\n"); runFor(4.0);
    check(motor[0].cmd() == -100 && motor[1].cmd() == -200, "per motor: M1 6 V -> 100, M2 12 V -> 200 (%d, %d)", motor[0].cmd(), motor[1].cmd());
    send("limitV=24\n"); send("rpm=140\n"); runFor(10.0);
    check(fabs(w(0) - 140.0) < 6.0 && fabs(w(1) - 140.0) < 6.0, "limitV=24 removes the cap, speed back to target (%.0f, %.0f rpm)", w(0), w(1));
    send("\n"); runFor(4.0); send("trip=25\n"); send("tripT=0.25\n");
  }

  printf("\n== 9. (info) how the current-filter time constant affects settling, M1 target 100 rpm ==\n");
  const float taus[3] = {1.6f, 0.5f, 0.2f};
  for (int k = 0; k < 3; k++) {
    send("sel=b\n");
    char cmdline[40];
    snprintf(cmdline, sizeof(cmdline), "tau=%.2f\n", taus[k]);
    send(cmdline);
    send("ramp=312.5\n");
    send("rpm=100\n");
    runFor(8.0);                                     // at rest first, lets filter and motor settle at 0
    send("\n");                                      // start
    printf("  tau=%.1f s:", taus[k]);
    double marks[5] = {1.0, 2.0, 4.0, 8.0, 15.0}, prev = 0;
    for (int m = 0; m < 5; m++) {
      runFor(marks[m] - prev); prev = marks[m];
      printf("  %4.0fs: %6.2f rpm", marks[m], w(0));
    }
    printf("\n");
    send("\n");                                      // stop again
    runFor(5.0);
  }

  printf("\n== TX buffer ==\n");
  check(Serial.blockEvents == 0, "no print ever overflowed the 64-byte TX buffer (%ld events, %lu us blocked)", Serial.blockEvents, Serial.blockedUs);

  printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
