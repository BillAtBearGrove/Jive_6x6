MotorProject - master/slave link - 2026-11-29
==============================================

Six-motor drive: three Arduino Mega 2560, each with a Pololu Dual G2 High-Power
Motor Shield 24v18 (two motors per board). One Mega is the master, two are slaves.

FOLDER LAYOUT
  MotorCore/              ONE sketch for all three boards. Open MotorCore.ino.
    MotorCore.ino           tasks, serial commands, faults, master/slave logic
    src/                    everything else the sketch uses (the IDE compiles src/ and its subfolders)
      MotorChannel.h/.cpp     one motor: model estimate, feedforward, PID, output ramp,
                              current limiter, voltage cap, overcurrent trip
      PID.h / PID.cpp         your PID class (one added overload: calc() with dT)
      SliceScheduler/         cooperative scheduler with sliced tasks
      MotorLink/              two-way UART link, CRC-16 framing
  extras/                 not used by MotorCore: HC05_Joystick (standalone HC-05 / DIYables joystick
                          test, for when the Bluetooth goes into the master), the earlier SpecialPID
                          library, and the examples / library.properties of SliceScheduler and MotorLink
  tests/                  host simulations, g++ only:  sh run_tests.sh

BUILD
  All of the project's own code lives in MotorCore/src/. The Arduino IDE compiles everything under a
  sketch's src/ folder along with the sketch, and the sketch includes it with
      #include "src/SliceScheduler/SliceScheduler.h"
      #include "src/MotorLink/MotorLink.h"
      #include "src/MotorChannel.h"
  so there is nothing to install for it, and no folder outside MotorCore is needed.
  If you previously installed SliceScheduler or MotorLink in the IDE's libraries folder, they are
  not used (the quoted includes take the sketch's own copies), but remove them to avoid confusion.
  Only the Pololu "DualG2HighPowerMotorShield" library comes from the Library Manager.

  Open MotorCore/MotorCore.ino. Board = Mega 2560. Serial monitor 115200, Newline.
  Set the role in ONE line near the top of MotorCore.ino and upload to each board:
         #define ROLE ROLE_MASTER        (the board that will also get the joysticks / Bluetooth)
         #define ROLE ROLE_SLAVE         (both slaves)
         #define ROLE ROLE_STANDALONE    (one board on its own, as before)
  Each board prints "role: ..." at start-up (the standalone role prints nothing extra).

WIRING (all Megas are 5 V logic, no level shifting; common GND is required)
  master pin 16 (TX2) -> slave 1 pin 15 (RX3)       master pin 17 (RX2) <- slave 1 pin 14 (TX3)
  master pin 18 (TX1) -> slave 2 pin 15 (RX3)       master pin 19 (RX1) <- slave 2 pin 14 (TX3)
  master GND -- slave 1 GND -- slave 2 GND
  (As far as I know the G2 shield does not use pins 14-19; check your shield's pin table.)
  Motor numbering on the master: M1, M2 = its own; M3, M4 = slave 1 L, R; M5, M6 = slave 2 L, R.

HOW IT WORKS
  Every 10 ms the master sends each slave a command packet (speed target and current budget for
  its two motors); each slave answers with a status packet (fast current of both motors and
  fault flags). Packets have a CRC-16; a damaged packet is dropped, never trusted.
  Slave: if no valid command arrives for 100 ms it ramps its motors to 0 rpm.
  Master: starting (<enter>) needs both links up. Then ANY of these latches a fault and ramps
  ALL SIX motors to 0: a slave reports a driver fault or overcurrent trip, the master's own
  driver faults or trips, or a link is lost while running. Send r on the master to clear it
  (it also asks the slaves to clear theirs; the fault must be gone, and it says if not).
  Settings (Kp, limitA, trip, ...) belong to the board you type them on: tune a slave's motors
  on that slave's USB port. On a slave, <enter> and rpm are refused (the master decides).

MASTER-ONLY COMMANDS
  sel=1..6   one motor (3-6 are on the slaves)     sel=a  all six     sel=b  M1+M2 (its own)
  rpm=60     speed for the selected motors         rpm    shows all six targets
  totalA=30  total current budget for all six motors, amps (0 = off, the default)
  m          also shows each slave's link state, currents and flags, and the budgets

CURRENT BUDGET
  Each motor gets its own measured current plus an equal share of the headroom left under
  totalA (never below 1 A). Six motors stalled at once settle at totalA/6 each; one stalled
  motor gets what the others leave. The budget only ever LOWERS a motor's own limitA.
  It is a steady-state limit: in the simulation, six motors stalling at the same instant from
  140 rpm drew over 60 A in total for about 170 ms before the limiters took hold. Size the
  supply and fuse for that surge (a slow-blow fuse tolerates it), not only for totalA.

TEST RESULTS AT THIS POINT (simulation, not hardware)
  link_test, core_test, system_test: all pass, built from a copy of the MotorCore folder only.
  The sketch has NOT been compiled for the Mega or built by the Arduino IDE here (no AVR
  toolchain). Hardware timing for the 4-slice medium task and the link has not been measured:
  please repeat the t reading on the master, motors running, plotting on.

NOT DONE YET
  - Analog joysticks (2, later 4, switch-selectable) and HC-05 Bluetooth on the master
  - Per-motor fitting of Ke / R / V0 for motor 2 and the slave motors; PID / tau tuning on hardware
  - Stall-release speed overshoot; current limiter accuracy below ~1 A
  - Unverified: return type of getM1CurrentMilliamps() in the Pololu library
  - Sliced tasks never skip periods, so nothing in the sketch may block for many milliseconds.
