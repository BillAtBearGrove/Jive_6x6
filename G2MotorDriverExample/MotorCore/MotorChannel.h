#ifndef MOTOR_CHANNEL_H
#define MOTOR_CHANNEL_H

#include <Arduino.h>
#include "PID.h"

// Everything one motor needs, kept in one place so two motors can share the
// same code. All time-based settings are in per-second units, so they keep
// their meaning if you change the task rates.
struct MotorSettings {
  // ---- motor model (from your measured data) ----
  float Ke = 0.116f;          // volts per rpm
  float R  = 1.13f;           // ohms
  float V0 = 0.92f;           // volts

  // ---- PID (same meaning as in your PID class: Ki, Kd, iForget and the
  //      rate limit are per millisecond) ----
  float Kp = 0.1f;
  float Ki = 0.1f;
  float Kd = 0.4f;
  float iForget = 0.005f;
  float pidRateLim = 0.001f;  // PID output change per ms (output range is -1..1)

  // ---- limits ----
  float rpmMax  = 150.0f;
  float supplyV = 24.0f;
  int   maxOut  = 400;        // driver command range is -maxOut..maxOut

  // ---- time-based settings ----
  float rampCountsPerSec = 312.5f;   // output ramp, normal running AND shutdown
                                     // (your 0.25 counts per 0.8 ms step)
  float rpmRampPerSec    = 6250.0f;  // speed-command ramp (your 5 rpm per 0.8 ms step)
  float currentTauS      = 1.6f;     // current filter time constant (your filt=0.0005 at 0.8 ms)
};

class MotorChannel {
public:
  MotorSettings s;

  void begin();                              // call once in setup()
  void applySettings();                      // call after changing s.Kp, s.Ki, ...

  // Fast task: feed in a raw current reading in amps.
  void updateCurrent(float ampsRaw, float dtS);

  // Medium task: set the wanted speed, then run one control step.
  void setTarget(float rpm);
  void step(float dtS);

  void stop();                               // zero everything now (fault, shutdown)

  float target() const { return _target; }
  float rpmCmd() const { return _rpmCmd; }   // ramped speed command
  float rpmEst() const { return _rpmEst; }   // model-based speed estimate
  float amps()   const { return _amps; }     // filtered current
  float pidOut() const { return _pidOut; }
  int   cmd()    const { return _cmd; }      // value to send to the driver

private:
  float estimateRpm() const;

  PID   _pid;
  float _target = 0.0f;
  float _rpmCmd = 0.0f;
  float _rpmEst = 0.0f;
  float _amps = 0.0f;
  bool  _ampsInit = false;
  float _pidOut = 0.0f;
  float _cmdF = 0.0f;        // command before rounding (keeps the ramp fractions)
  int   _cmd = 0;
};

#endif
