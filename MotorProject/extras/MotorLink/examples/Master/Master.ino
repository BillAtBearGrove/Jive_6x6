// MotorLink example, master side: send speed targets, read back the slave's currents.
// Wire master Serial2 TX2(16)->slave RX3(15), master RX2(17)<-slave TX3(14), common GND.
#include <MotorLink.h>

MotorLink slave1(Serial2);

void setup() {
  Serial.begin(115200);
  Serial2.begin(115200);
}

void loop() {
  static uint32_t last = 0;
  slave1.poll();
  if (millis() - last >= 10) {
    last += 10;
    LinkCommand c;
    c.rpm[0] = 60.0f;                       // motor L
    c.rpm[1] = -60.0f;                      // motor R
    c.budgetA[0] = c.budgetA[1] = LINK_NO_BUDGET;
    c.flags = 0;
    slave1.sendCommand(c);
  }
  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print(slave1.linkOk() ? F("link ok  ") : F("link DOWN  "));
    Serial.print(slave1.status().amps[0], 2); Serial.print(F(" A  "));
    Serial.print(slave1.status().amps[1], 2); Serial.println(F(" A"));
  }
}
