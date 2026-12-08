// Fake Pololu driver + a simple motor model, for host tests.
// Calling a driver function advances the fake clock by roughly what it costs on a Mega.
#ifndef DUALG2_STUB_H
#define DUALG2_STUB_H
#include "Arduino.h"

struct Plant {
  double w = 0, V = 0;                 // speed (rpm) and applied volts
  unsigned long last = 0;
  double Ke = 0.1157, R = 1.12, V0 = 0.92, tau = 0.15, iLoad = 0.30;
  bool fault = false;
  bool locked = false;                 // rotor held: speed forced to zero (stall)
  void advance(unsigned long now) {
    double dt = (double)(unsigned long)(now - last) * 1e-6;
    last = now;
    if (locked) { w = 0; return; }
    double av = fabs(V);
    double wss = (av > V0 + R * iLoad) ? (av - V0 - R * iLoad) / Ke : 0.0;
    if (V < 0) wss = -wss;
    w += (wss - w) * (1.0 - exp(-dt / tau));
  }
  double current() const {             // amps, magnitude
    double av = fabs(V);
    double i = (av - V0 - Ke * fabs(w)) / R;
    if (i < 0.0) i = 0.0;
    if (fabs(w) > 1.0 && i < iLoad) i = iLoad;
    return i;
  }
};
extern Plant g_plant[2];
extern bool g_driversEnabled;

class DualG2HighPowerMotorShield24v18 {
public:
  void init() {}
  void calibrateCurrentOffsets() {}
  void enableDrivers() { g_driversEnabled = true; }
  void disableDrivers() {
    for (int i = 0; i < 2; i++) { g_plant[i].advance(g_us); g_plant[i].V = 0; }
    g_driversEnabled = false;
  }
  void setM1Speed(int s) { set(0, s); }
  void setM2Speed(int s) { set(1, s); }
  unsigned int getM1CurrentMilliamps() { return cur(0); }
  unsigned int getM2CurrentMilliamps() { return cur(1); }
  bool getM1Fault() { g_us += 4; return g_plant[0].fault; }
  bool getM2Fault() { g_us += 4; return g_plant[1].fault; }
private:
  void set(int i, int s) {
    g_us += 8;
    g_plant[i].advance(g_us);
    g_plant[i].V = g_driversEnabled ? 24.0 * s / 400.0 : 0.0;
  }
  unsigned int cur(int i) {
    g_us += ((ADCSRA & 7) == 5) ? 30 : 112;   // one analogRead on a 16 MHz AVR: 112 us at the default ADC clock, about 30 us at /32
    g_plant[i].advance(g_us);
    return (unsigned int)(g_plant[i].current() * 1000.0);   // integer milliamps, like the real library
  }
};
#endif
