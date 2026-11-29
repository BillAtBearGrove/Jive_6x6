#include "MotorChannel.h"

static inline float sgnf(float x) { return (x > 0.0f) - (x < 0.0f); }   // -1, 0 or +1
static inline int roundToInt(float x) { return (int)(x >= 0.0f ? x + 0.5f : x - 0.5f); }

void MotorChannel::applySettings() {
  _pid.setLimits(-1.0f, 1.0f);
  _pid.setConstants(s.Kp, s.Ki, s.Kd, s.iForget);
  _pid.setRateLimit(s.pidRateLim);
}

void MotorChannel::begin() {
  applySettings();
  _ampsInit = false;
  _amps = 0.0f;
  stop();
}

void MotorChannel::stop() {
  _rpmCmd = 0.0f;
  _rpmEst = 0.0f;
  _pidOut = 0.0f;
  _cmdF = 0.0f;
  _cmd = 0;
  _pid.reset();
}

void MotorChannel::updateCurrent(float ampsRaw, float dtS) {
  if (!_ampsInit) {               // first sample: start the filter at the reading
    _amps = ampsRaw;
    _ampsInit = true;
    return;
  }
  float alpha = dtS / (s.currentTauS + dtS);          // first-order low-pass
  _amps += (ampsRaw - _amps) * alpha;
}

void MotorChannel::setTarget(float rpm) {
  _target = constrain(rpm, -s.rpmMax, s.rpmMax);
}

// rpm = (v - Vo - i*R) / Ke, using the command that was last sent.
float MotorChannel::estimateRpm() const {
  float v = fabsf(s.supplyV * (float)_cmd / (float)s.maxOut);
  float rpm = (v - s.V0 - _amps * s.R) / s.Ke;
  rpm = constrain(rpm, 0.0f, s.rpmMax * 1.1f);
  return (_cmd < 0) ? -rpm : rpm;
}

void MotorChannel::step(float dtS) {
  // 1) ramp the speed command toward the target
  float rpmStep = s.rpmRampPerSec * dtS;
  if (_rpmCmd < _target) {
    _rpmCmd = constrain(_rpmCmd + rpmStep, -s.rpmMax, _target);
  } else if (_rpmCmd > _target) {
    _rpmCmd = constrain(_rpmCmd - rpmStep, _target, s.rpmMax);
  }

  // 2) model-based speed estimate
  _rpmEst = estimateRpm();

  // Fully at rest: keep the PID clean and skip the rest.
  if (_rpmCmd == 0.0f && _cmd == 0) {
    _pid.reset();
    _pidOut = 0.0f;
    _cmdF = 0.0f;
    return;
  }

  // 3) feedforward plus PID (dT in ms, as your PID class expects)
  float ff = (s.V0 * sgnf(_rpmCmd) + s.Ke * _rpmCmd) / s.supplyV;
  _pidOut = _pid.calc(_rpmCmd - _rpmEst, ff, dtS * 1000.0f);

  // 4) output ramp with zero-crossing protection. Shutdown and direction
  //    changes ramp to zero at the same rate as normal operation.
  float stepCounts = s.rampCountsPerSec * dtS;
  if (_rpmCmd == 0.0f || _rpmCmd * (float)_cmd < 0.0f) {
    if      (_cmdF >  stepCounts) _cmdF -= stepCounts;
    else if (_cmdF < -stepCounts) _cmdF += stepCounts;
    else                          _cmdF  = 0.0f;
  } else {
    float target = (float)s.maxOut * _pidOut;
    _cmdF = constrain(target, _cmdF - stepCounts, _cmdF + stepCounts);
    _cmdF = constrain(_cmdF, -(float)s.maxOut, (float)s.maxOut);
  }
  _cmd = roundToInt(_cmdF);
}
