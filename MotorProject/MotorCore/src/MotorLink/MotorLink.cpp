#include "MotorLink.h"

MotorLink::MotorLink(Stream& port, uint32_t timeoutMs)
    : _port(port), _timeout(timeoutMs), _maxRpm(1000.0f), _maxAmps(200.0f),
      _state(S_SYNC1), _crc(0xFFFF), _rxCrc(0), _type(0), _len(0), _idx(0),
      _lastMs(0), _haveAny(false), _good(0), _bad(0), _skipped(0) {
  memset(_pay, 0, sizeof(_pay));
  memset(&_cmd, 0, sizeof(_cmd));
  memset(&_st, 0, sizeof(_st));
  _cmd.budgetA[0] = _cmd.budgetA[1] = LINK_NO_BUDGET;
}

// CRC-16/CCITT-FALSE: poly 0x1021 (init 0xFFFF is applied by the caller).
uint16_t MotorLink::crc16(uint16_t crc, uint8_t b) {
  crc ^= (uint16_t)b << 8;
  for (uint8_t i = 0; i < 8; i++) {
    crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

uint8_t MotorLink::payloadLenFor(uint8_t type) {
  if (type == TYPE_COMMAND) return COMMAND_PAYLOAD;
  if (type == TYPE_STATUS)  return STATUS_PAYLOAD;
  return 0;
}

// ---------------------------------------------------------------- sending
bool MotorLink::send(uint8_t type, const uint8_t* payload, uint8_t len) {
  uint8_t total = len + 6;
  if (_port.availableForWrite() < total) {      // never block: skip this one, send the next
    _skipped++;
    return false;
  }
  uint8_t p[COMMAND_LEN];
  p[0] = SYNC1;
  p[1] = SYNC2;
  p[2] = type;
  p[3] = len;
  memcpy(p + 4, payload, len);
  uint16_t c = 0xFFFF;
  for (uint8_t i = 2; i < 4 + len; i++) c = crc16(c, p[i]);
  p[4 + len] = (uint8_t)(c >> 8);
  p[5 + len] = (uint8_t)(c & 0xFF);
  _port.write(p, total);
  return true;
}

bool MotorLink::sendCommand(const LinkCommand& c) {
  uint8_t pay[COMMAND_PAYLOAD];
  memcpy(pay,      c.rpm,     8);
  memcpy(pay + 8,  c.budgetA, 8);
  pay[16] = c.flags;
  return send(TYPE_COMMAND, pay, COMMAND_PAYLOAD);
}

bool MotorLink::sendStatus(const LinkStatus& s) {
  uint8_t pay[STATUS_PAYLOAD];
  memcpy(pay, s.amps, 8);
  pay[8] = s.flags;
  return send(TYPE_STATUS, pay, STATUS_PAYLOAD);
}

// -------------------------------------------------------------- receiving
uint8_t MotorLink::poll() {
  uint8_t got = 0;
  while (_port.available() > 0) {
    got |= feed((uint8_t)_port.read());
  }
  return got;
}

static bool finiteIn(float v, float lo, float hi) {
  return !isnan(v) && !isinf(v) && v >= lo && v <= hi;
}

uint8_t MotorLink::feed(uint8_t b) {
  switch (_state) {
    case S_SYNC1:
      if (b == SYNC1) _state = S_SYNC2;
      break;

    case S_SYNC2:
      if (b == SYNC2)      _state = S_TYPE;
      else if (b == SYNC1) _state = S_SYNC2;     // A5 A5 5A: stay armed
      else                 _state = S_SYNC1;
      break;

    case S_TYPE:
      _type = b;
      _crc = crc16(0xFFFF, b);
      _state = S_LEN;
      break;

    case S_LEN:
      if (payloadLenFor(_type) == 0 || b != payloadLenFor(_type)) {   // unknown type or wrong length: resync
        _bad++;
        _state = (b == SYNC1) ? S_SYNC2 : S_SYNC1;
        break;
      }
      _len = b;
      _crc = crc16(_crc, b);
      _idx = 0;
      _state = S_PAYLOAD;
      break;

    case S_PAYLOAD:
      _pay[_idx++] = b;
      _crc = crc16(_crc, b);
      if (_idx >= _len) _state = S_CRC_HI;
      break;

    case S_CRC_HI:
      _rxCrc = (uint16_t)b << 8;
      _state = S_CRC_LO;
      break;

    case S_CRC_LO: {
      _state = S_SYNC1;
      _rxCrc |= b;
      if (_rxCrc != _crc) {
        _bad++;
        break;
      }
      if (_type == TYPE_COMMAND) {
        LinkCommand c;
        memcpy(c.rpm,     _pay,     8);
        memcpy(c.budgetA, _pay + 8, 8);
        c.flags = _pay[16];
        if (!finiteIn(c.rpm[0], -_maxRpm, _maxRpm) || !finiteIn(c.rpm[1], -_maxRpm, _maxRpm) ||
            !finiteIn(c.budgetA[0], 0.0f, LINK_NO_BUDGET) || !finiteIn(c.budgetA[1], 0.0f, LINK_NO_BUDGET)) {
          _bad++;
          break;
        }
        _cmd = c;
        _lastMs = millis();
        _haveAny = true;
        _good++;
        return GOT_COMMAND;
      } else {
        LinkStatus s;
        memcpy(s.amps, _pay, 8);
        s.flags = _pay[8];
        if (!finiteIn(s.amps[0], 0.0f, _maxAmps) || !finiteIn(s.amps[1], 0.0f, _maxAmps)) {
          _bad++;
          break;
        }
        _st = s;
        _lastMs = millis();
        _haveAny = true;
        _good++;
        return GOT_STATUS;
      }
    }
  }
  return 0;
}

bool MotorLink::linkOk() const {
  return _haveAny && (uint32_t)(millis() - _lastMs) <= _timeout;
}

uint32_t MotorLink::msSinceLast() const {
  return _haveAny ? (uint32_t)(millis() - _lastMs) : 0xFFFFFFFFUL;
}
