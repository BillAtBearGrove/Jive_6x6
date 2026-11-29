#include "Arduino.h"
#define PID PIDOrig
#include "original_pid/PID.h"
#include "original_pid/PID.cpp"
bool echo = false;
static PIDOrig p;
void orig_init(float Kp, float Ki, float Kd, float iF, float rl) {
  p.setLimits(-1, 1); p.setConstants(Kp, Ki, Kd, iF); p.setRateLimit(rl); p.reset();
}
float orig_calc(float e, float ff) { return p.calc(e, ff); }
