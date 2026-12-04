#ifndef PID_H
#define PID_H

#include "Arduino.h"

// Your PID class, unchanged except for ONE addition: a calc() overload that
// takes dT (in milliseconds) from the caller instead of reading millis().
//
// Why: calc(error, FF) measures dT with millis(), which only ticks once per
// millisecond. At a sub-millisecond loop that gives dT = 1 ms on most calls and
// dT = 0.0001 ms on the rest, and those calls freeze the output and wipe the
// integrator. With a fixed scheduler period the caller knows dT exactly.
//
// Ki, Kd, iForget and the rate limit are all "per millisecond" quantities
// because of how dT is used, so your tuned values carry over to any loop rate
// as long as the real dT is passed in.
class PID
{
  public:
    PID();
    float calc(float error, float FFterm = 0);                  // original: dT from millis()
    float calc(float error, float FFterm, float dT_ms);         // new: dT given in ms
    void setConstants(float Kp_, float Ki_, float Kd_, float iForget_ = 0); // setConstants(float Kp, float Ki, float Kd, optional float iForget = 0)
    void setLimits(float Out_min_, float Out_max_);
    void setRateLimit(float rateLimInc_, float rateLimDec_ = 0);
    void reset(float resetValue = 0);
    // last terms of calc(), for plotting only (read-only)
    float lastP() const { return lastPterm; }
    float lastI() const { return lastIterm; }
    float lastD() const { return lastDterm; }

  private:
    float Kp = 0.1;
    float Ki = 0;
    float Kd = 0;
    float iForget = 0;
    float Iterm_prev = 0;
    float errorPrev = 0;
    float Out_min = -1;
    float Out_max = 1;
    float Out_prev = 0;
    float lastPterm = 0, lastIterm = 0, lastDterm = 0;
    float rateLimInc = 10000; // effectively disabled as default
    float rateLimDec = 10000;
    unsigned long previousTime = millis(); // init at current time
};

#endif
