#include "SpecialPID.h"

SpecialPID::SpecialPID()
    : _kp(0.0f), _ki(0.0f), _kd(0.0f),
      _minOut(-1.0e9f), _maxOut(1.0e9f),
      _alpha(0.0f),
      _integral(0.0f), _prevError(0.0f), _dFiltered(0.0f),
      _pTerm(0.0f), _iTerm(0.0f), _dTerm(0.0f),
      _lastMicros(0), _first(true) {}

void SpecialPID::setGains(float kp, float ki, float kd) {
  _kp = kp;
  _ki = ki;
  _kd = kd;
}

void SpecialPID::setOutputLimits(float minOut, float maxOut) {
  if (minOut > maxOut) return;
  _minOut = minOut;
  _maxOut = maxOut;
}

void SpecialPID::setDerivativeFilter(float alpha) {
  if (alpha < 0.0f) alpha = 0.0f;
  if (alpha > 0.999f) alpha = 0.999f;
  _alpha = alpha;
}

void SpecialPID::reset() {
  _integral = 0.0f;
  _prevError = 0.0f;
  _dFiltered = 0.0f;
  _pTerm = _iTerm = _dTerm = 0.0f;
  _first = true;
}

float SpecialPID::compute(float error, float feedforward) {
  unsigned long now = micros();
  float dt = 0.0f;
  if (!_first) {
    dt = (now - _lastMicros) * 1.0e-6f;  // unsigned math handles rollover
  }
  _lastMicros = now;
  return compute(error, feedforward, dt);
}

float SpecialPID::compute(float error, float feedforward, float dt) {
  // Proportional
  _pTerm = _kp * error;

  // Derivative (skipped on first call or if dt is invalid)
  float derivative = 0.0f;
  if (!_first && dt > 0.0f) {
    float raw = (error - _prevError) / dt;
    _dFiltered = _alpha * _dFiltered + (1.0f - _alpha) * raw;
    derivative = _dFiltered;
  }
  _dTerm = _kd * derivative;

  // Integral (accumulate only when dt is valid)
  float newIntegral = _integral;
  if (!_first && dt > 0.0f) {
    newIntegral += error * dt;
  }
  _iTerm = _ki * newIntegral;

  float output = _pTerm + _iTerm + _dTerm + feedforward;

  // Clamp output with conditional-integration anti-windup:
  // only keep the new integral if the output isn't saturated in the
  // direction the error is pushing it.
  if (output > _maxOut) {
    output = _maxOut;
    if (error < 0.0f) _integral = newIntegral;
  } else if (output < _minOut) {
    output = _minOut;
    if (error > 0.0f) _integral = newIntegral;
  } else {
    _integral = newIntegral;
  }

  _prevError = error;
  _first = false;
  return output;
}
