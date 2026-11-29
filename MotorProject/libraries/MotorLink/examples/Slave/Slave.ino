// SLAVE Mega: receives rpmCmd_L and rpmCmd_R from the master on Serial3.
//
//   Slave pin 15 (RX3) <- Master TX (16 or 18)
//   Slave pin 14 (TX3) -> Master RX (17 or 19)
//   GND shared with the master.
//
// The same sketch runs on both slaves.

#include <MotorLink.h>

MotorLink link(Serial3, 100);            // 100 ms without a valid packet = link lost

const float MAX_RPM = 200.0f;            // anything beyond this is rejected as corrupt

float rpmCmd_L = 0.0f;                   // use these in your existing control code
float rpmCmd_R = 0.0f;

void setup() {
  Serial.begin(115200);
  Serial3.begin(115200);
  link.setRpmLimit(MAX_RPM);             // reject (never clamp) out-of-range values
}

void loop() {
  link.poll();                           // call every pass; it never blocks

  if (link.linkOk()) {
    rpmCmd_L = link.rpmL();
    rpmCmd_R = link.rpmR();
  } else {
    // Failsafe: link lost. A zero command triggers your controlled ramp-down.
    rpmCmd_L = 0.0f;
    rpmCmd_R = 0.0f;
  }

  // ---- your existing 1 ms control code goes here, using rpmCmd_L / rpmCmd_R ----

  // Debug print every 200 ms (leave out of the fast loop once it works).
  static uint32_t nextPrint = 0;
  if ((int32_t)(millis() - nextPrint) >= 0) {
    nextPrint = millis() + 200;
    Serial.print("L=");  Serial.print(rpmCmd_L);
    Serial.print(" R="); Serial.print(rpmCmd_R);
    Serial.print(" ok="); Serial.print(link.linkOk());
    Serial.print(" good="); Serial.print(link.goodPackets());
    Serial.print(" bad=");  Serial.println(link.badPackets());
  }
}
