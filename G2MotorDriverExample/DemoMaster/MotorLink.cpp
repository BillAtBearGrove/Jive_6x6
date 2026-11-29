#include "MotorLink.h"

MotorLink::MotorLink(Stream& port, uint32_t timeoutMs)
    : _port(port), _timeout(timeoutMs), _maxAbs(1000.0f),
      _state(S_SYNC1), _crc(0xFFFF), _rxCrc(0), _type(0), _idx(0),
      _rpmL(0.0f), _rpmR(0.0f), _lastMs(0), _haveAny(false),
      _good(0), _bad(0) {
  memset(_pay, 0, sizeof(_pay));
}

// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF (init applied by the caller).
uint16_t MotorLink::crc16(uint16_t crc, uint8_t b) {
  crc ^= (uint16_t)b << 8;
  for (uint8_t i = 0; i < 8; i++) {
    crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

void MotorLink::sendSetpoints(float rpmL, float rpmR) {
  uint8_t p[PACKET_LEN];
  p[0] = SYNC1;
  p[1] = SYNC2;
  p[2] = TYPE_SETPOINTS;
  p[3] = PAYLOAD_LEN;
  memcpy(p + 4, &rpmL, 4);
  memcpy(p + 8, &rpmR, 4);

  uint16_t c = 0xFFFF;
  for (uint8_t i = 2; i < 12; i++) c = crc16(c, p[i]);
  p[12] = (uint8_t)(c >> 8);
  p[13] = (uint8_t)(c & 0xFF);

  _port.write(p, PACKET_LEN);   // 14 bytes fits in the Mega's 64-byte TX buffer
}

bool MotorLink::poll() {
  bool got = false;
  while (_port.available() > 0) {
    if (feed((uint8_t)_port.read())) got = true;
  }
  return got;
}

bool MotorLink::feed(uint8_t b) {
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
      if (b != PAYLOAD_LEN) {                    // wrong length: resync
        _bad++;
        _state = (b == SYNC1) ? S_SYNC2 : S_SYNC1;
        break;
      }
      _crc = crc16(_crc, b);
      _idx = 0;
      _state = S_PAYLOAD;
      break;

    case S_PAYLOAD:
      _pay[_idx++] = b;
      _crc = crc16(_crc, b);
      if (_idx >= PAYLOAD_LEN) _state = S_CRC_HI;
      break;

    case S_CRC_HI:
      _rxCrc = (uint16_t)b << 8;
      _state = S_CRC_LO;
      break;

    case S_CRC_LO: {
      _state = S_SYNC1;
      _rxCrc |= b;
      if (_rxCrc != _crc || _type != TYPE_SETPOINTS) {
        _bad++;
        break;
      }
      float l, r;
      memcpy(&l, _pay, 4);
      memcpy(&r, _pay + 4, 4);
      if (isnan(l) || isinf(l) || isnan(r) || isinf(r) ||
          fabs(l) > _maxAbs || fabs(r) > _maxAbs) {
        _bad++;
        break;
      }
      _rpmL = l;
      _rpmR = r;
      _lastMs = millis();
      _haveAny = true;
      _good++;
      return true;
    }
  }
  return false;
}

bool MotorLink::linkOk() const {
  return _haveAny && (uint32_t)(millis() - _lastMs) <= _timeout;
}

uint32_t MotorLink::msSinceLast() const {
  return _haveAny ? (uint32_t)(millis() - _lastMs) : 0xFFFFFFFFUL;
}
