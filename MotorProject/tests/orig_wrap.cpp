#include "Arduino.h"
#define PID PIDOrig
#include "/tmp/claude-0/-home-claude/a397ded9-059b-5359-8449-4274edaef2bc/scratchpad/pidtest/PID.h"
#include "/tmp/claude-0/-home-claude/a397ded9-059b-5359-8449-4274edaef2bc/scratchpad/pidtest/PID.cpp"
bool echo = false;
static PIDOrig p;
void orig_init(float Kp, float Ki, float Kd, float iF, float rl) {
  p.setLimits(-1, 1); p.setConstants(Kp, Ki, Kd, iF); p.setRateLimit(rl); p.reset();
}
float orig_calc(float e, float ff) { return p.calc(e, ff); }
