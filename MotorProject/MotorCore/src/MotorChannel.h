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
  int   maxOut  = 400;        // driver command range is -maxOut..maxOut (full scale, leave it)
  float limitV  = 24.0f;      // output voltage cap, volts. At or above supplyV = no cap.
                              // A cap of V volts limits the command to V / supplyV of full scale.

  // ---- time-based settings ----
  float rampCountsPerSec = 312.5f;   // output ramp, normal running AND shutdown
                                     // (your 0.25 counts per 0.8 ms step)
  float rpmRampPerSec    = 200.0f;   // speed-command ramp, rpm per second (200 = 0 to 150 rpm in 0.75 s)
  float currentTauS      = 1.6f;     // current filter time constant (your filt=0.0005 at 0.8 ms)
                                     // used only by the rpm estimate; lower it if you want a faster estimate

  // ---- current limit (the limiter) ----
  // The limiter lowers the allowed output while the fast current is above the limit
  // and lets it back up when it is below. Torque follows current, so this is also
  // the torque limit for testing. The master can only lower it (setBudgetLimit).
  float currentLimitA = 15.0f;       // amps per motor
  float limGain       = 0.5f;        // output fraction per second, per amp over the limit
  float ampsFastTauS  = 0.03f;       // fast current filter used by the limiter and the trip

  // ---- overcurrent trip (separate from the limiter; checked in the fast task) ----
  float tripAmps  = 25.0f;           // trip when the fast current is above this ...
  float tripTimeS = 0.25f;           // ... for this long (leaky timer)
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

  // Master/slave: the master can lower this motor's limit below currentLimitA.
  // Pass a big number (the default) for "no budget limit".
  void  setBudgetLimit(float amps) { _budgetA = amps; }
  float limitA() const { return _budgetA < s.currentLimitA ? _budgetA : s.currentLimitA; }  // limit in force now

  bool  tripped() const { return _tripped; }  // overcurrent trip, latched until clearTrip()
  void  clearTrip();

  float ampsFast() const { return _ampsFast; }   // fast filtered current (also what the slave reports)
  float limitFrac() const { return _lim; }       // 1.0 = no limiting, 0.0 = fully limited
  float tripTimer() const { return _overS; }     // seconds over the trip level so far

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
  float _amps = 0.0f;        // slow filtered current (rpm estimate)
  float _ampsFast = 0.0f;    // fast filtered current (limiter, trip)
  bool  _ampsInit = false;
  float _lim = 1.0f;         // allowed output, fraction of full scale
  float _budgetA = 1000.0f;  // limit from the master
  float _overS = 0.0f;
  bool  _tripped = false;
  float _pidOut = 0.0f;
  float _cmdF = 0.0f;        // command before rounding (keeps the ramp fractions)
  int   _cmd = 0;
};

#endif
