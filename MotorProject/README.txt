MotorProject baseline - 2026-11-29
===================================

Six-motor drive: three Arduino Mega 2560, each with a Pololu Dual G2 High-Power
Motor Shield 24v18 (two motors per board). One Mega will be the master.

CONTENTS
  MotorCore/            The motor sketch (open MotorCore.ino). Runs on all three Megas.
                          MotorCore.ino   scheduler tasks, serial commands, fault handling
                          MotorChannel.*  one motor: model estimate, feedforward, PID,
                                          output ramp, current limiter, voltage cap, trip
                          PID.h / PID.cpp your PID class (one added overload: calc() with dT)
  libraries/
    SliceScheduler/     cooperative micros() scheduler with sliced tasks (REQUIRED by MotorCore)
    MotorLink/          UART setpoint link with CRC-16 (NOT yet used by MotorCore; master/slave step)
    SpecialPID/         earlier PID library example (NOT used by MotorCore)
  HC05_Joystick/        standalone HC-05 / DIYables joystick test sketch (not yet in MotorCore)
  tests/                host-side simulation of MotorCore (g++ only, no hardware): sh run_tests.sh

INSTALL
  1. Copy the folders inside libraries/ into your Arduino libraries folder
     (usually Documents/Arduino/libraries), then restart the Arduino IDE.
  2. Install the Pololu "DualG2HighPowerMotorShield" library (Library Manager).
  3. Open MotorCore/MotorCore.ino, board = Arduino Mega 2560. Serial monitor 115200, Newline.

STATE AT THIS BASELINE
  Tasks: fast 2 ms, medium 10 ms (3 slices: M1, M2, serial), slow 100 ms (10 slices, plot).
  Measured on hardware with motors running, plotting on, fast command traffic:
    fast late 416 us / run 480 us, medium late 187 us / run 680 us, slow run 548 us, 0 overruns.
  Serial commands:  <enter> run/stop, sel=1|2|b, 75 or rpm=75,
    Kp Ki Kd iForget pidRate | Ke R Vo | tau ramp rpmRamp | limitA limitAGain iTau limitV | trip tripT,
    a setting's name alone shows its value (both motors); m measure, p plot, t timing, r clear fault, h help.
  Current limiter (limitA), voltage cap (limitV), overcurrent trip (trip/tripT) are implemented.
  Default limitA = 15 A, trip = 25 A for 0.25 s, limitV = 24 V (no cap): set them before testing.
  Limiter accuracy at very low currents is limited by the shield's current sense (about 0.24 A
  per ADC count, my estimate) and is untested against a proper motor fixture.

NOT DONE YET
  - Master/slave link (MotorLink integration, two-way: setpoints + budgets down, currents + status up)
  - Analog joysticks (2, later 4 channels, switch-selectable) and HC-05 Bluetooth on the master
  - Per-motor fitting of Ke / R / V0 for motor 2 (defaults are motor 1's)
  - Tuning of PID and tau on hardware; stall-release overshoot (see notes) not yet addressed
  - Unverified: return type of getM1CurrentMilliamps() in the Pololu library (sketch divides by 1000.0f either way)
