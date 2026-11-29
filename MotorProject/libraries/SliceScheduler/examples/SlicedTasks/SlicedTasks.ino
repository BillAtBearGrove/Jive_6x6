// Requires the SpecialPID and SliceScheduler libraries.
//
//   1 ms   : read sensor, run PID, drive output
//   10 ms  : sliced into 5 pieces (one every 2 ms): filter + setpoint ramp
//   100 ms : telemetry and timing stats
//
// Target board: Arduino Mega 2560 (works on any AVR board).

#include <SpecialPID.h>
#include <SliceScheduler.h>

// ---------- Hardware ----------
const uint8_t SENSOR_PIN = A0;
const uint8_t OUTPUT_PIN = 9;   // PWM

// ---------- Shared data ----------
// All tasks run from loop(), one at a time, so they never interrupt each
// other and plain globals are safe to share. (If you later touch these from
// an ISR, mark them volatile and wrap multi-byte reads/writes in
// noInterrupts()/interrupts().)
//
// Rule for sliced tasks: other tasks run BETWEEN your slices, so
//   - take a snapshot of the inputs you need in the first slice,
//   - keep intermediate results in private static variables,
//   - publish results to the shared struct in the LAST slice, all together,
//     so other tasks never see a half-updated set of values.
struct SharedData {
  float measurement;   // written by 1 ms task
  float command;       // written by 1 ms task
  float setpoint;      // written by 10 ms task (published in last slice)
  float filtered;      // written by 10 ms task (published in last slice)
};
SharedData g = {0.0f, 0.0f, 512.0f, 0.0f};

SpecialPID pid;
SliceScheduler sched;
int8_t id1ms, id10ms, id100ms;

// ---------- 1 ms task ----------
void task1ms() {
  g.measurement = analogRead(SENSOR_PIN);
  float error = g.setpoint - g.measurement;
  float feedforward = g.setpoint * 0.1f;
  g.command = pid.compute(error, feedforward, 0.001f);   // fixed dt = 1 ms
  analogWrite(OUTPUT_PIN, (int)g.command);
}

// ---------- 10 ms task, sliced ----------
const uint8_t SLICES_10MS = 5;        // 10 ms / 5 = a slice every 2 ms
const float TARGET = 600.0f;          // where the setpoint should end up
const float MAX_STEP = 2.0f;          // max setpoint change per 10 ms cycle

void task10ms(uint8_t slice) {
  // Private working state, invisible to other tasks until published.
  static float snap = 0.0f, stage1 = 0.0f, stage2 = 0.0f, nextSetpoint = 512.0f;

  switch (slice) {
    case 0:   // snapshot inputs
      snap = g.measurement;
      break;
    case 1:   // filter stage 1
      stage1 += 0.2f * (snap - stage1);
      break;
    case 2:   // filter stage 2 (two cascaded first-order stages)
      stage2 += 0.2f * (stage1 - stage2);
      break;
    case 3: { // rate-limit the setpoint toward the target
      float step = TARGET - g.setpoint;   // only this task writes g.setpoint
      if (step > MAX_STEP) step = MAX_STEP;
      if (step < -MAX_STEP) step = -MAX_STEP;
      nextSetpoint = g.setpoint + step;
      break;
    }
    case 4:   // publish everything at once
      g.setpoint = nextSetpoint;
      g.filtered = stage2;
      break;
  }
}

// ---------- 100 ms task ----------
void task100ms() {
  // Keep each line under ~60 bytes so it fits in the Mega's 64-byte Serial
  // TX buffer. A full buffer makes print() block, which would delay the
  // 1 ms task.
  Serial.print(g.setpoint, 1);  Serial.print(' ');
  Serial.print(g.filtered, 1);  Serial.print(' ');
  Serial.print(g.command, 1);   Serial.print(" | ");
  Serial.print(sched.maxLateUs(id1ms));   Serial.print(' ');   // 1 ms jitter
  Serial.print(sched.maxRunUs(id1ms));    Serial.print(' ');   // 1 ms run time
  Serial.print(sched.maxLateUs(id10ms));  Serial.print(' ');   // slice lateness
  Serial.println(sched.overrunCount(id1ms));                   // missed slots
}

void setup() {
  Serial.begin(115200);
  pinMode(OUTPUT_PIN, OUTPUT);

  pid.setGains(1.2f, 0.5f, 0.05f);
  pid.setOutputLimits(0.0f, 255.0f);
  pid.setDerivativeFilter(0.8f);

  // Registration order = priority (first added wins when several are due).
  id1ms   = sched.addTask(task1ms, 1000);
  id10ms  = sched.addSlicedTask(task10ms, 10000, SLICES_10MS);
  id100ms = sched.addTask(task100ms, 100000, 3000);   // 3 ms phase offset

  sched.begin();   // last thing in setup()
}

void loop() {
  sched.run();     // keep loop() free of delay() and other blocking calls
}
