#ifndef MOTOR_LINK_H
#define MOTOR_LINK_H

#include <Arduino.h>

// Two-way link between the master and ONE slave over a UART (one MotorLink object
// per serial port). The master sends a command packet every 10 ms; the slave
// answers with a status packet every 10 ms.
//
//   master -> slave  LinkCommand: speed target and current budget for motor L and R,
//                                 plus a flags byte (clear fault request)
//   slave -> master  LinkStatus:  fast filtered current for motor L and R,
//                                 plus a flags byte (fault, overcurrent trip, limiting)
//
// Frame:  0xA5 0x5A | type | length | payload | CRC16 (high byte first)
//   type 0x01 = command, payload 17 bytes -> 23 bytes on the wire
//   type 0x02 = status,  payload  9 bytes -> 15 bytes on the wire
// CRC16 (CCITT, poly 0x1021, init 0xFFFF) covers type, length and payload.
// Floats go out as raw IEEE-754 little-endian bytes (AVR and ARM Arduinos).
//
// Nothing here blocks. send...() returns false, and sends nothing, if the port's
// transmit buffer cannot take the whole frame. After garbage or a lost byte the
// parser resynchronises on the next 0xA5 0x5A. A packet with a bad CRC, a wrong
// length, a NaN/Inf, or a value outside the limits below is rejected, never clamped,
// so corrupted data cannot turn into a full-speed command.

struct LinkCommand {
  float   rpm[2];        // speed target, motor L (0) and R (1)
  float   budgetA[2];    // current budget per motor, amps. 900 or more means "no budget limit"
  uint8_t flags;         // LINK_CMD_* bits
};

struct LinkStatus {
  float   amps[2];       // fast filtered current per motor, amps
  uint8_t flags;         // LINK_ST_* bits
};

const uint8_t LINK_CMD_CLEAR_FAULT = 0x01;   // slave: try to clear a latched fault

const uint8_t LINK_ST_FAULT        = 0x01;   // a fault is latched on this board
const uint8_t LINK_ST_OVERCURRENT  = 0x02;   // ... and it was the overcurrent trip
const uint8_t LINK_ST_M1           = 0x04;   // motor L is involved in the fault
const uint8_t LINK_ST_M2           = 0x08;   // motor R is involved in the fault
const uint8_t LINK_ST_LIMITING     = 0x10;   // a current limiter is holding the output down
const uint8_t LINK_ST_NO_COMMAND   = 0x20;   // this board is NOT hearing the master (its commands do not arrive)

const float LINK_NO_BUDGET = 1000.0f;        // budgetA value meaning "none"

class MotorLink {
public:
  static const uint8_t SYNC1 = 0xA5;
  static const uint8_t SYNC2 = 0x5A;
  static const uint8_t TYPE_COMMAND = 0x01;
  static const uint8_t TYPE_STATUS  = 0x02;
  static const uint8_t COMMAND_PAYLOAD = 17;
  static const uint8_t STATUS_PAYLOAD  = 9;
  static const uint8_t COMMAND_LEN = COMMAND_PAYLOAD + 6;   // 23 bytes
  static const uint8_t STATUS_LEN  = STATUS_PAYLOAD + 6;    // 15 bytes

  // Bits returned by poll().
  static const uint8_t GOT_COMMAND = 0x01;
  static const uint8_t GOT_STATUS  = 0x02;

  // port: e.g. Serial2. You still call Serial2.begin(baud) yourself.
  // timeoutMs: linkOk() turns false if no valid packet arrives for this long.
  MotorLink(Stream& port, uint32_t timeoutMs = 100);

  // ---- sending ----
  bool sendCommand(const LinkCommand& c);   // master -> slave
  bool sendStatus(const LinkStatus& s);     // slave -> master

  // ---- receiving ----
  // Limits used to reject bad packets.
  void setRpmLimit(float maxAbsRpm)    { _maxRpm = maxAbsRpm; }   // default 1000
  void setCurrentLimit(float maxAmps)  { _maxAmps = maxAmps; }    // default 200

  // Read all pending bytes. Returns GOT_COMMAND and/or GOT_STATUS for what
  // arrived (valid packets only). Call it often.
  uint8_t poll();

  const LinkCommand& command() const { return _cmd; }   // last valid command
  const LinkStatus&  status()  const { return _st; }    // last valid status

  bool     linkOk() const;                 // valid packet within timeoutMs?
  uint32_t msSinceLast() const;            // ms since the last valid packet (huge if none yet)
  bool     everReceived() const { return _haveAny; }
  uint32_t goodPackets() const { return _good; }
  uint32_t badPackets()  const { return _bad; }
  uint32_t skippedSends() const { return _skipped; }   // sends refused for lack of TX room

private:
  enum State : uint8_t { S_SYNC1, S_SYNC2, S_TYPE, S_LEN, S_PAYLOAD, S_CRC_HI, S_CRC_LO };

  uint8_t feed(uint8_t b);
  bool    send(uint8_t type, const uint8_t* payload, uint8_t len);
  static uint16_t crc16(uint16_t crc, uint8_t b);
  static uint8_t  payloadLenFor(uint8_t type);

  Stream& _port;
  uint32_t _timeout;
  float _maxRpm, _maxAmps;

  State    _state;
  uint16_t _crc, _rxCrc;
  uint8_t  _type, _len, _idx;
  uint8_t  _pay[COMMAND_PAYLOAD];

  LinkCommand _cmd;
  LinkStatus  _st;
  uint32_t _lastMs;
  bool     _haveAny;
  uint32_t _good, _bad, _skipped;
};

#endif
