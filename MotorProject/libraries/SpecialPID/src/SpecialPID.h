#ifndef SPECIAL_PID_H
#define SPECIAL_PID_H

#include <Arduino.h>

class SpecialPID {
public:
  SpecialPID();

  // Set the PID gains.
  void setGains(float kp, float ki, float kd);

  // Clamp the final command (also used for integrator anti-windup).
  void setOutputLimits(float minOut, float maxOut);

  // Low-pass filter on the derivative term.
  // 0 = no filtering, closer to 1 = heavier filtering (0 <= alpha < 1).
  void setDerivativeFilter(float alpha);

  // Clear integrator and derivative history (call when re-enabling control).
  void reset();

  // Run one PID step.
  //   error       : setpoint - measurement
  //   feedforward : value added directly to the output
  // Returns the PID command (P + I + D + feedforward), clamped to the limits.
  // dt is measured automatically from micros().
  float compute(float error, float feedforward = 0.0f);

  // Same as compute(), but you supply dt in seconds (useful for fixed-rate loops).
  float compute(float error, float feedforward, float dtSeconds);

  // Read back values (handy for debugging / plotting).
  float getKp() const { return _kp; }
  float getKi() const { return _ki; }
  float getKd() const { return _kd; }
  float getPTerm() const { return _pTerm; }
  float getITerm() const { return _iTerm; }
  float getDTerm() const { return _dTerm; }

private:
  float _kp, _ki, _kd;
  float _minOut, _maxOut;
  float _alpha;

  float _integral;
  float _prevError;
  float _dFiltered;
  float _pTerm, _iTerm, _dTerm;

  unsigned long _lastMicros;
  bool _first;
};

#endif
