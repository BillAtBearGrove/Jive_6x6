#ifndef MOTOR_LINK_H
#define MOTOR_LINK_H

#include <Arduino.h>

// Point-to-point setpoint link between a master and one slave over a UART.
//
// One MotorLink object per serial port. The master calls sendSetpoints();
// the slave calls poll() often and reads rpmL() / rpmR() / linkOk().
//
// Packet (14 bytes, about 1.2 ms at 115200 baud):
//   0xA5 0x5A | type (0x01) | length (8) | float rpmL | float rpmR | CRC16
// CRC16 (CCITT, poly 0x1021, init 0xFFFF, sent high byte first) covers type,
// length and payload. Floats are sent as raw IEEE-754 little-endian bytes,
// which is what AVR and ARM Arduinos use.
//
// The parser never blocks. After garbage or a lost byte it resynchronises on
// the next 0xA5 0x5A. It rejects NaN/Inf and any value whose magnitude is
// above the limit set with setRpmLimit(). A rejected packet is simply ignored
// (the previous values stay, and linkOk() times out if it keeps happening).
class MotorLink {
public:
  static const uint8_t SYNC1 = 0xA5;
  static const uint8_t SYNC2 = 0x5A;
  static const uint8_t TYPE_SETPOINTS = 0x01;
  static const uint8_t PAYLOAD_LEN = 8;
  static const uint8_t PACKET_LEN = 14;

  // port: e.g. Serial2. You still call Serial2.begin(baud) yourself.
  // timeoutMs: linkOk() turns false if no valid packet arrives for this long.
  MotorLink(Stream& port, uint32_t timeoutMs = 100);

  // ---- master side ----
  void sendSetpoints(float rpmL, float rpmR);

  // ---- slave side ----
  // Largest |rpm| you will accept (default 1000). Packets with a bigger
  // value are rejected, not clamped, so corrupted data can never become a
  // full-speed command.
  void setRpmLimit(float maxAbsRpm) { _maxAbs = maxAbsRpm; }

  // Read all pending bytes. Returns true if at least one new valid packet
  // arrived during this call. Call it every pass through loop().
  bool poll();

  float rpmL() const { return _rpmL; }      // last valid values
  float rpmR() const { return _rpmR; }
  bool  linkOk() const;                     // valid packet within timeoutMs?
  uint32_t msSinceLast() const;             // ms since last valid packet
  uint32_t goodPackets() const { return _good; }
  uint32_t badPackets()  const { return _bad; }

private:
  enum State : uint8_t { S_SYNC1, S_SYNC2, S_TYPE, S_LEN, S_PAYLOAD, S_CRC_HI, S_CRC_LO };

  bool feed(uint8_t b);
  static uint16_t crc16(uint16_t crc, uint8_t b);

  Stream& _port;
  uint32_t _timeout;
  float _maxAbs;

  State    _state;
  uint16_t _crc;
  uint16_t _rxCrc;
  uint8_t _type;
  uint8_t _idx;
  uint8_t _pay[PAYLOAD_LEN];

  float    _rpmL, _rpmR;
  uint32_t _lastMs;
  bool     _haveAny;
  uint32_t _good, _bad;
};

#endif
