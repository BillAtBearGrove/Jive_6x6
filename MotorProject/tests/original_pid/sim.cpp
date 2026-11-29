#include <stdio.h>
#include <math.h>
static unsigned long g_us = 0;
unsigned long millis();
#define private public
#include "PID.h"
#undef private
bool echo = false;
unsigned long millis() { return g_us / 1000; }

struct Result { double finalErr, avgAbsI, frozenFrac, avgOut; };

// first-order motor/speed model; FF is deliberately 10% too low so the integrator has real work to do
Result run(unsigned long period_us, double seconds, double Kp, double Ki, double Kd, double iForget, double rateLim, bool print) {
  g_us = 5000000;                                  // start at 5 s so millis() is not near 0
  PID pid; pid.setLimits(-1, 1); pid.setConstants(Kp, Ki, Kd, iForget); pid.setRateLimit(rateLim);
  const double Ke = 0.1157, V0 = 0.92, tau = 0.15, rpmCmd = 100.0;
  double w = 0, sumI = 0, sumErr = 0, sumOut = 0; long n = 0, nLast = 0, frozen = 0;
  unsigned long prevMs = millis();
  long steps = (long)(seconds * 1e6 / period_us);
  for (long k = 0; k < steps; k++) {
    g_us += period_us;
    unsigned long ms = millis();
    if (ms == prevMs) frozen++;                    // millis() has not changed -> dT = 0.0001 inside calc()
    prevMs = ms;
    double ffTrue = (V0 + Ke * rpmCmd) / 24.0;
    float out = pid.calc((float)(rpmCmd - w), (float)(0.9 * ffTrue));
    double V = 24.0 * out;
    double wss = V > V0 ? (V - V0) / Ke : 0.0;
    w += (wss - w) * (period_us * 1e-6) / tau;
    n++;
    sumI += fabs(pid.Iterm_prev);
    if (k >= steps - (long)(0.5e6 / period_us)) { sumErr += rpmCmd - w; sumOut += out; nLast++; }
    if (print && k % (long)(0.5e6 / period_us) == 0)
      printf("   t=%4.1fs  rpm=%6.1f  out=%.3f  Iterm=%.4f\n", k * period_us * 1e-6, w, out, pid.Iterm_prev);
  }
  return { sumErr / nLast, sumI / n, (double)frozen / n, sumOut / nLast };
}

int main() {
  // your tuning from the sketch
  const double Kp = 0.1, Ki = 0.1, Kd = 0.4, iF = 0.005, rl = 0.001;
  printf("target 100 rpm, FF intentionally 10%% low (a working integrator must correct it)\n\n");

  printf("your class, 0.8 ms loop (your current setup):\n");
  Result a = run(800, 6, Kp, Ki, Kd, iF, rl, true);
  printf("  steps where millis() had not changed (dT=0.0001): %.1f%%\n", a.frozenFrac * 100);
  printf("  mean |Iterm_prev| = %.5f   final error (last 0.5 s) = %+.2f rpm\n\n", a.avgAbsI, a.finalErr);

  printf("your class, exact 10 ms loop, same gains:\n");
  Result b = run(10000, 6, Kp, Ki, Kd, iF, rl, true);
  printf("  steps where millis() had not changed: %.1f%%\n", b.frozenFrac * 100);
  printf("  mean |Iterm_prev| = %.5f   final error (last 0.5 s) = %+.2f rpm\n\n", b.avgAbsI, b.finalErr);

  printf("your class, exact 2 ms loop, same gains:\n");
  Result c = run(2000, 6, Kp, Ki, Kd, iF, rl, false);
  printf("  mean |Iterm_prev| = %.5f   final error (last 0.5 s) = %+.2f rpm\n", c.avgAbsI, c.finalErr);
  return 0;
}
