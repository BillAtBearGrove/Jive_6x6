#include "MotorChannel.h"

static inline float sgnf(float x) { return (x > 0.0f) - (x < 0.0f); }   // -1, 0 or +1
static inline int roundToInt(float x) { return (int)(x >= 0.0f ? x + 0.5f : x - 0.5f); }

// Moves c toward t: away from zero at incR, toward zero at decR (units per second). Passing through zero
// uses the Dec rate up to zero and the Inc rate for the rest of the step.
static float rampValue(float c, float t, float incR, float decR, float dtS) {
  if (c > 0.0f && t < c) {                       // coming down from the positive side
    float stop = (t > 0.0f) ? t : 0.0f;
    float room = c - stop;
    float can  = decR * dtS;
    if (can <= room) return c - can;
    if (t < 0.0f) return -fminf(-t, incR * (dtS - room / decR));
    return stop;
  }
  if (c < 0.0f && t > c) {                       // coming up from the negative side
    float stop = (t < 0.0f) ? t : 0.0f;
    float room = stop - c;
    float can  = decR * dtS;
    if (can <= room) return c + can;
    if (t > 0.0f) return fminf(t, incR * (dtS - room / decR));
    return stop;
  }
  if (t > c) return fminf(c + incR * dtS, t);    // c >= 0: away from zero
  if (t < c) return fmaxf(c - incR * dtS, t);    // c <= 0: away from zero
  return c;
}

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
  _lim = 1.0f;
  _pid.reset();
}

void MotorChannel::clearTrip() {
  _tripped = false;
  _overS = 0.0f;
  _ampsInit = false;              // restart the filters from the next reading
}

void MotorChannel::updateCurrent(float ampsRaw, float dtS) {
  if (!_ampsInit) {               // first sample: start the filters at the reading
    _amps = ampsRaw;
    _ampsFast = ampsRaw;
    _ampsInit = true;
    return;
  }
  float alpha = dtS / (s.currentTauS + dtS);          // first-order low-pass
  if (!_burstOn) _amps += (ampsRaw - _amps) * alpha;
  float alphaF = dtS / (s.ampsFastTauS + dtS);
  _ampsFast += (ampsRaw - _ampsFast) * alphaF;

  // Overcurrent trip: leaky timer, so a current flickering around the level still trips.
  if (_ampsFast > s.tripAmps) {
    _overS += dtS;
    if (_overS >= s.tripTimeS) _tripped = true;
  } else if (_overS > 0.0f) {
    _overS -= dtS;
    if (_overS < 0.0f) _overS = 0.0f;
  }
}

void MotorChannel::setBurstAmps(float ampsAvg, float dtS) {
  if (!_ampsInit) { _amps = ampsAvg; return; }
  float alpha = dtS / (s.currentTauS + dtS);
  _amps += (ampsAvg - _amps) * alpha;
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
  // 0) current limiter: integrate the allowed output down while the fast current is
  //    over the limit, and back up (to 1.0) while it is under. The PID gets the same
  //    range as its output limits, so its integrator cannot wind up against it.
  _lim += s.limGain * (limitA() - _ampsFast) * dtS;
  _lim = constrain(_lim, 0.0f, 1.0f);

  // Output cap as a fraction of full scale: the tighter of the current limiter and the
  // voltage cap (limitV / supplyV).
  float vFrac = constrain(s.limitV / s.supplyV, 0.0f, 1.0f);
  float capFrac = (_lim < vFrac) ? _lim : vFrac;
  _pid.setLimits(-capFrac, capFrac);

  // 1) ramp the speed command toward the target. Away from zero uses the Inc rate, toward zero the Dec rate;
  //    a reversal goes toward zero at Dec, then away from zero at Inc, within the same step if need be.
  // The R*I term assumes the motor is being driven. While the command is coming down (slowing, or reversing
  // through zero) the load may be pushing the motor instead, and the current sensor cannot show the sign,
  // so the term is released until the command has settled.
  bool slowing = (fabsf(_target) < fabsf(_rpmCmd)) || (_target * _rpmCmd < 0.0f);
  _rpmCmd = constrain(rampValue(_rpmCmd, _target, s.rpmRampIncPerSec, s.rpmRampDecPerSec, dtS), -s.rpmMax, s.rpmMax);

  // 2) model-based speed estimate
  _rpmEst = estimateRpm();

  // 3) The PID is reset whenever the speed command is zero (including while the output
  //    is still ramping down, when the PID output is not used) and whenever the output
  //    command is zero (starting from rest, or passing through zero on a reversal).
  //    With both at zero there is nothing left to do. Otherwise: feedforward plus PID
  //    (dT in ms, as your PID class expects).
  if (_rpmCmd == 0.0f) {
    _pid.reset();
    _pidOut = 0.0f;
    _ffTerm = 0.0f;
    if (_cmd == 0) {
      _cmdF = 0.0f;
      return;
    }
  } else {
    if (_cmd == 0) _pid.reset();
    {                                                   // release / re-engage the R*I term at riSlewPerSec
      float want = slowing ? 0.0f : 1.0f;
      float d = s.riSlewPerSec * dtS;
      _riGain += constrain(want - _riGain, -d, d);
    }
    float ff = (s.V0 * sgnf(_rpmCmd) + s.Ke * _rpmCmd + s.ffRI * s.R * _amps * _riGain * sgnf(_rpmCmd)) / s.supplyV;   // + the R*I drop from the load
    _ffTerm = ff;
    _pidOut = _pid.calc(_rpmCmd - _rpmEst, ff, dtS * 1000.0f);
  }

  // 4) output ramp with zero-crossing protection. Shutdown and direction
  //    changes ramp to zero at the same rate as normal operation.
  if (_rpmCmd == 0.0f || _rpmCmd * (float)_cmd < 0.0f) {
    _cmdF = rampValue(_cmdF, 0.0f, 0.0f, s.rampDecCountsPerSec, dtS);        // down to zero at the Dec rate
  } else {
    float target = (float)s.maxOut * _pidOut;
    _cmdF = rampValue(_cmdF, target, s.rampIncCountsPerSec, s.rampDecCountsPerSec, dtS);
    _cmdF = constrain(_cmdF, -(float)s.maxOut, (float)s.maxOut);
  }
  // The caps act at once, not at the ramp rate: a stall cannot wait for a slow ramp-down.
  float cap = capFrac * (float)s.maxOut;
  _cmdF = constrain(_cmdF, -cap, cap);
  _cmd = roundToInt(_cmdF);
}
