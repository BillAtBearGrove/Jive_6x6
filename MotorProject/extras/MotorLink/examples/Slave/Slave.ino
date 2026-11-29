// MotorLink example, slave side: receive speed targets, answer with currents.
#include <MotorLink.h>

MotorLink link(Serial3, 100);

void setup() {
  Serial.begin(115200);
  Serial3.begin(115200);
  link.setRpmLimit(150.0f);
}

void loop() {
  static uint32_t last = 0;
  link.poll();
  if (millis() - last >= 10) {
    last += 10;
    LinkStatus s;
    s.amps[0] = 0.0f;                       // put the measured currents here
    s.amps[1] = 0.0f;
    s.flags = 0;
    link.sendStatus(s);
    float rpmL = link.linkOk() ? link.command().rpm[0] : 0.0f;   // failsafe: 0 rpm if the link is down
    float rpmR = link.linkOk() ? link.command().rpm[1] : 0.0f;
    (void)rpmL; (void)rpmR;                 // use them to drive the motors
  }
}
