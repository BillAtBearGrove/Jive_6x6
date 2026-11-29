// MASTER Mega: sends rpm setpoints to two slave Megas.
//
//   Master pin 16 (TX2) -> Slave 1 pin 15 (RX3)    Master pin 17 (RX2) <- Slave 1 pin 14 (TX3)
//   Master pin 18 (TX1) -> Slave 2 pin 15 (RX3)    Master pin 19 (RX1) <- Slave 2 pin 14 (TX3)
//   GND of all three boards tied together.
//
// Serial3 (14/15) stays free for the Bluetooth module, Serial (USB) for debug.

#include <MotorLink.h>

MotorLink slave1(Serial2);   // pins 16 / 17
MotorLink slave2(Serial1);   // pins 18 / 19

// Commands for the 4 motors. Fill these from your joystick mixing code.
float rpmCmd_L1 = 0, rpmCmd_R1 = 0;   // slave 1: left and right motor
float rpmCmd_L2 = 0, rpmCmd_R2 = 0;   // slave 2: left and right motor

// Demo pattern so you can see it work: steps 0, +60, 0, -60 rpm every 3 s.
static float demo() {
  static const float steps[4] = {0.0f, 60.0f, 0.0f, -60.0f};
  return steps[(millis() / 3000UL) % 4];
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200);
  Serial2.begin(115200);
}

void loop() {
  static uint32_t nextSend = 0;
  uint32_t now = millis();

  if ((int32_t)(now - nextSend) >= 0) {
    nextSend = now + 10;                 // 100 Hz; also acts as the heartbeat

    // Replace these four lines with your real commands.
    rpmCmd_L1 = demo();   rpmCmd_R1 = demo();
    rpmCmd_L2 = demo();   rpmCmd_R2 = -demo();

    slave1.sendSetpoints(rpmCmd_L1, rpmCmd_R1);
    slave2.sendSetpoints(rpmCmd_L2, rpmCmd_R2);
  }
}
