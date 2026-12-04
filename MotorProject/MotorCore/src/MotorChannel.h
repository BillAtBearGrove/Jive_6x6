#ifndef MOTOR_CHANNEL_H
#define MOTOR_CHANNEL_H

#include <Arduino.h>
#include "PID.h"

// ---- WHICH MOTOR IS ON THIS BOARD? Change only this number, then upload to that board. ----
//   1164046, 1188843 or 1165865 (the part numbers below). It sets Ke, R and V0 for both motors
//   of the board. Both motors on a board must be the same type; the Ke= R= Vo= commands can
//   still tune one motor while running (not saved). To add a motor: one more #elif block below.
#ifndef MOTOR_PN
#define MOTOR_PN 1164046
#endif

// Motor model, from your measured data:  Ke volts per rpm, R ohms, V0 volts.
#if MOTOR_PN == 1164046
  #define MOTOR_KE 0.116f
  #define MOTOR_R  1.13f
  #define MOTOR_V0 0.92f
#elif MOTOR_PN == 1188843
  #define MOTOR_KE 0.140f
  #define MOTOR_R  1.00f
  #define MOTOR_V0 1.00f
#elif MOTOR_PN == 1165865
  #define MOTOR_KE 0.130f
  #define MOTOR_R  0.43f
  #define MOTOR_V0 1.88f
#else
  #error "MOTOR_PN must be 1164046, 1188843 or 1165865 (see the top of MotorChannel.h)"
#endif

// Everything one motor needs, kept in one place so two motors can share the
// same code. All time-based settings are in per-second units, so they keep
// their meaning if you change the task rates.
struct MotorSettings {
  // ---- motor model (chosen by MOTOR_PN above) ----
  float Ke = MOTOR_KE;        // volts per rpm
  float R  = MOTOR_R;         // ohms
  float V0 = MOTOR_V0;        // volts
  float riSlewPerSec = 5.0f;         // the R*I term is released / re-engaged at this rate (1.0 = full in one second)
  float ffRI = 1.0f;                 // fraction of R*I (filtered current) added to the feedforward: 1 = full, 0 = off

  // ---- PID (same meaning as in your PID class: Ki, Kd, iForget and the
  //      rate limit are per millisecond) ----
  float Kp = 0.0030f;
  float Ki = 0.0030f;
  float Kd = 0.0020f;
  float iForget = 0.00f;
  float pidRateLim = 0.0015f;  // PID output change per ms (output range is -1..1)

  // ---- limits ----
  float rpmMax  = 150.0f;
  float supplyV = 24.0f;
  int   maxOut  = 400;        // driver command range is -maxOut..maxOut (full scale, leave it)
  float limitV  = 24.0f;      // output voltage cap, volts. At or above supplyV = no cap.
                              // A cap of V volts limits the command to V / supplyV of full scale.

  // ---- time-based settings ----
  float rampIncCountsPerSec = 300.0f;  // output ramp AWAY from zero, counts per second (400 counts = full supply)
  float rampDecCountsPerSec = 900.0f;  // output ramp TOWARD zero, counts per second; also the shutdown and fault
                                       // ramp, and the reversal slow-down to zero
  float rpmRampIncPerSec = 40.0f;    // speed-command ramp AWAY from zero, rpm per second (60 = 0 to 150 rpm in 2.5 s)
  float rpmRampDecPerSec = 140.0f;   // speed-command ramp TOWARD zero, rpm per second (a reversal slows at this
                                     // rate to 0, then speeds up at the Inc rate)
  float currentTauS      = 0.2f;     // current filter time constant (your filt=0.0005 at 0.8 ms)
                                     // used only by the rpm estimate; lower it if you want a faster estimate

  // ---- current limit (the limiter) ----
  // The limiter lowers the allowed output while the fast current is above the limit
  // and lets it back up when it is below. Torque follows current, so this is also
  // the torque limit for testing. The master can only lower it (setBudgetLimit).
  float currentLimitA = 20.0f;       // amps per motor
  float limGain       = 2.5f;        // output fraction per second, per amp over the limit
  float ampsFastTauS  = 0.015f;       // fast current filter used by the limiter and the trip

  // ---- overcurrent trip (separate from the limiter; checked in the fast task) ----
  float tripAmps  = 35.0f;           // trip when the fast current is above this ...
  float tripTimeS = 0.25f;           // ... for this long (leaky timer)
};

class MotorChannel {
public:
  MotorSettings s;

  void begin();                              // call once in setup()
  void applySettings();                      // call after changing s.Kp, s.Ki, ...

  // Fast task: feed in a raw current reading in amps.
  void updateCurrent(float ampsRaw, float dtS);

  // Burst mode: the sketch averages several readings just before the step and gives the result here. While
  // burst mode is on, the slow filter (rpm estimate, R*I term) is fed from this and not from the fast task.
  void setBurstMode(bool on) { _burstOn = on; }
  void setBurstAmps(float ampsAvg, float dtS);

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
  float pidP() const { return _pid.lastP(); }   // PID terms and feedforward, fraction of full scale (for plotting)
  float pidI() const { return _pid.lastI(); }
  float pidD() const { return _pid.lastD(); }
  float ffTerm() const { return _ffTerm; }
  float riGain() const { return _riGain; }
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
  float _ffTerm = 0.0f;
  float _riGain = 1.0f;      // 1 = R*I term fully applied, 0 = released (slowing down)
  bool  _burstOn = false;
  float _cmdF = 0.0f;        // command before rounding (keeps the ramp fractions)
  int   _cmd = 0;
};

#endif
