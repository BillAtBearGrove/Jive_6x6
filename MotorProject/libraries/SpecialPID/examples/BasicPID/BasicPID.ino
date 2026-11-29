#include <SpecialPID.h>

SpecialPID pid;

const int SENSOR_PIN = A0;   // measurement (e.g. position / temperature)
const int OUTPUT_PIN = 9;    // PWM output to actuator

float setpoint = 512.0f;     // target in raw ADC counts

void setup() {
  Serial.begin(115200);
  pinMode(OUTPUT_PIN, OUTPUT);

  pid.setGains(1.2f, 0.5f, 0.05f);       // Kp, Ki, Kd
  pid.setOutputLimits(0.0f, 255.0f);     // matches analogWrite range
  pid.setDerivativeFilter(0.8f);         // smooth the D term
}

void loop() {
  float measurement = analogRead(SENSOR_PIN);
  float error = setpoint - measurement;

  // Feedforward: a known baseline command for this setpoint.
  // Here it's a simple proportional guess; replace with your own model.
  float feedforward = setpoint * 0.1f;

  float command = pid.compute(error, feedforward);

  analogWrite(OUTPUT_PIN, (int)command);

  Serial.print(error);
  Serial.print(',');
  Serial.println(command);

  delay(10);  // ~100 Hz loop
}
