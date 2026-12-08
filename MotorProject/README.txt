MotorProject - master/slave + HC-05 joystick drive - 2026-12-03 (baseline 2 + console + fault report + split ramps)
===========================================================================

Six-motor drive: three Arduino Mega 2560, each with a Pololu Dual G2 High-Power
Motor Shield 24v18 (two motors per board). One Mega is the master, two are slaves.
The master (or a single standalone board) has an HC-05 Bluetooth module; a phone joystick
(DIYables app) drives the machine: X and Y become a left and a right speed.

FOLDER LAYOUT
  MotorCore/              ONE sketch for all boards. Open MotorCore.ino.
    MotorCore.ino           tasks, serial commands, faults, master/slave logic, HC-05 joystick
    src/                    everything else the sketch uses (the IDE compiles src/ and its subfolders)
      MotorChannel.h/.cpp     one motor: model estimate, feedforward, PID, output ramp,
                              current limiter, voltage cap, overcurrent trip. MOTOR_PN and the
                              per-board defaults (rpmMax, limitV, limitA ...) are at the top of the .h
      PID.h / PID.cpp         your PID class (one added overload: calc() with dT)
      SliceScheduler/         cooperative scheduler with sliced tasks
      MotorLink/              two-way UART link, CRC-16 framing
  extras/                 not used by MotorCore: HC05_Joystick (standalone HC-05 raw-byte test),
                          the earlier SpecialPID library, examples / library.properties of the two libraries
  tests/                  host simulations, g++ only:  sh run_tests.sh

BUILD
  Open MotorCore/MotorCore.ino. Board = Mega 2560. Serial monitor 115200, Newline.
  Only the Pololu "DualG2HighPowerMotorShield" library comes from the Library Manager; everything
  else is under MotorCore/src and is built with the sketch.
  Settings you edit, near the top of MotorCore.ino (upload to each board after changing):
         #define ROLE ROLE_STANDALONE    (the default) | ROLE_MASTER | ROLE_SLAVE
         #define SLAVES_CONNECTED 2      (master only: 1 or 2 slaves wired up)
         #define START_RUNNING 1         (default) run switches on by itself at power-up. A master waits until
                                         every slave answers in both directions; it never faults while waiting.
                                         <enter> while waiting cancels it; a fault cancels it for good.
         #define START_IN_DRIVE 1        (default) start in joystick drive mode (sel=d). Not used on a slave.
         #define BT_STATE_PIN 22         HC-05 STATE wire (-1 = not wired, no link check)
         #define CONSOLE_BT 0            1 = second HC-05 on Serial1 is a wireless laptop console (see below)
         #define CONSOLE_STATE_PIN 23    console HC-05 STATE wire (-1 = not wired, no link check)
  The three ROLE_* numbers above them (0, 1, 2) must not be changed; a mistake stops the build
  with a message. The master and the slaves must always run the same version of the files.
  In MotorChannel.h (every board carries its own copy of these numbers):
         #define MOTOR_PN 1165865        1164046 | 1188843 | 1165865: sets Ke, R, V0 for both motors of
                                         the board (both must be the same type). An unknown number stops the build.
         Kp 0, Ki 0, Kd 0 (PID off, feedforward only), iForget 0, pidRate 0.01 per ms, rpmMax 150, limitV 24 V (no cap), currentLimitA 20 A, limitAGain 2.5, iTau 15 ms,
         tripAmps 35 A, rampInc 300 / rampDec 900 counts/s, rpmRampInc 40 / rpmRampDec 140 rpm/s ...
  Start-up prints the motor model ("motor PN 1164046 Ke=0.116 R=1.13 V0=0.92"): check it after uploading.

WIRING (all Megas are 5 V logic, no level shifting; common GND is required)
  master pin 16 (TX2) -> slave 1 pin 15 (RX3)       master pin 17 (RX2) <- slave 1 pin 14 (TX3)
  master pin 18 (TX1) -> slave 2 pin 15 (RX3)       master pin 19 (RX1) <- slave 2 pin 14 (TX3)
  master GND -- slave 1 GND -- slave 2 GND
  Motor numbering: M1, M2 = master / standalone board;  M3, M4 = slave 1 (L, R);  M5, M6 = slave 2 (L, R).
  Left motors = M1, M3, M5.   Right motors = M2, M4, M6.   Positive rpm = forward on all motors.
  (Wire / flip a mirrored motor in hardware: md.flipM1(true) / md.flipM2(true) in setup().)
  HC-05 on Serial3 of the master or the standalone board, 9600 baud:
    Mega TX3 (14) -> 1k -> HC-05 RXD, with 2k from RXD to GND (5 V -> 3.3 V)
    Mega RX3 (15) <- HC-05 TXD          GND common         VCC from the 5 V supply
    HC-05 STATE pin -> Mega pin 22 (BT_STATE_PIN)

DRIVER FAULT DEBOUNCE
  The Pololu driver's FLT line is not latched by the driver (it switches its outputs off and recovers by
  itself); the sketch latches it. faultMs=20 makes the sketch wait until FLT has stayed low for 20 ms
  before it latches (0 = latch at once, the default; 0..500; a bare faultMs reads it). Test setting for
  chasing a start-up fault; a real short circuit then gets that much longer before the stop.
  trip= now accepts up to 100 A. A start-up fault with limitA/trip at their maximums and no OVERCURRENT
  in the message is the driver's own FLT (short circuit, undervoltage, over-temperature).

OUTPUT RAMP
  rampInc (away from zero, 300 counts/s) and rampDec (toward zero, 900 counts/s; also the shutdown / fault ramp and the
  reversal slow-down) limit how fast the driver command moves (400 counts = full supply). ramp=x sets both. Make them clearly
  faster than the speed ramps need (about Ke * rpm/s / supply * 400), or they become the real acceleration limit.
  Typed ranges: Kp, Ki, Kd 0..100.

FAULT CAUSE REPORT
  The FAULT line is printed once per fault (no repeats, no plot lines while faulted); the fault command prints the report again.

Feedforward
  feedforward = (Vo*sign + Ke*rpmCmd + ffRI*R*I) / supplyV, I = slow filtered current. ffRI= (default 1) sets the share of the R*I load term, 0 = off.

h and ?
  h prints a snapshot of every setting with its current value, in the form you can type back (Kp=0.003 ...). Values are M1's;
  a setting where M2 differs is listed again afterwards as 'M2 name=value'. ? prints the command list (also printed at power-up).

R*I release and burst sampling
  The R*I term is released while the speed command is coming down (or reversing) and eased back in at riSlew= per second (default 5 = 0.2 s).
  iBurst=N (1..32, default 32; 1 = off) averages N current readings right before each motor's step and feeds the slow filter (tau) from them,
  instead of from the 2 ms task. The 2 ms task still does the limiter and trip. With burst on the ADC clock runs at /32 (26 us per reading).
  Each burst costs about N x 40 us per motor per 10 ms. Check with the t command. Burst mode should let tau go lower with less noise.

PID tuning plot
  p turns the plot on. psel=0 is the normal plot (I1 I2 r1 r2 c1 c2 f1 f2). psel=1 / psel=2 plot the PID of motor 1 / motor 2:
    rc  speed command after the rate limit (rpm)       r  rpm estimate (the PID feedback)
    e   error rc - r (rpm)                              c  output command (counts, +-400 = +-24 V)
    p i d  PID terms, in counts                         f  feedforward, in counts
  c = f + p + i + d (within rounding and limits). pscale= (default 1) multiplies e, p, i and d so small signals are readable
  next to rc / r / c / f. Plot names are the Arduino Serial Plotter legend. tau defaults to 0.1 s.
  When a fault latches the board prints three lines (100 ms apart) and then the usual FAULT line:
    cause: DRIVER FLT M1 low 6 ms       the Pololu FLT line (short circuit / undervoltage / over-temperature)
    cause: SOFTWARE TRIP ...            the fast current stayed above trip= for tripT
    If 11.3 19.1 | Iavg 1.2 1.7 | raw pk 24.5 31.0     fast current, slow average, highest single raw reading
                                        since the run started (amps, M1 M2)
    cmd 134 131 | lim 1.00 1.00 | Ilim 10.0 10.0        command counts, limiter state, limit in force
  The command  fault  prints the last report again (also after r). A master prints only its own board's.

WIRELESS CONSOLE (CONSOLE_BT 1; standalone, or master with 1 slave)
  A second HC-05 on Serial1 lets a laptop send the same commands and see the same replies and plot lines
  wirelessly. USB keeps working at the same time (uploads, commands, output): both ports accept every
  command and every reply / plot line goes to both. It is a setting in the same sketch, not other code.
    Mega TX1 (18) -> 1k -> HC-05 RXD, with 2k from RXD to GND      Mega RX1 (19) <- HC-05 TXD
    HC-05 STATE pin -> Mega pin 23 (CONSOLE_STATE_PIN)             GND common, VCC 5 V
  The console HC-05 must run at 115200 baud (the joystick one stays at 9600): set it once with the AT
  commands (AT+UART=115200,0,0), pair it with the laptop and open its COM port in any serial monitor.
  Failsafe: if the console's STATE stays low 0.3 s after it had been up, every target goes to 0 and
  USB prints "CONSOLE LOST" (run stays on; type rpm= again after reconnecting). Not wired (-1) = no check.
  A master with 2 slaves cannot have it (Serial1 is slave 2's link): the build stops with a message.
  A slave cannot have it either. Plot lines are long: if the wireless link is slow, turn p off.

HOW THE LINK WORKS
  Every 10 ms the master sends each slave a command packet (speed target and current budget for
  its two motors); each slave answers with a status packet (fast current of both motors and
  fault flags). Packets have a CRC-16; a damaged packet is dropped, never trusted.
  Slave: if no valid command arrives for 100 ms it ramps its motors to 0 rpm AND reports
  "I do not hear you" in its status.
  Master: starting (<enter>) needs every slave's link working in BOTH directions. Then ANY of
  these latches a fault and ramps ALL motors to 0: a slave reports a driver fault or overcurrent
  trip, the master's own driver faults or trips, status packets stop arriving, or a slave reports
  that it no longer hears the master. Send r on the master to clear it (it also asks the slaves to
  clear theirs; the fault must be gone, and it says if not).
  Settings (Kp, limitA, trip, rpmRamp ...) belong to the board you type them on: tune a slave's
  motors on that slave's USB port. On a slave, <enter> and rpm are refused (the master decides).
  rpmRampInc (away from zero) and rpmRampDec (toward zero) default to 40 and 140 rpm/s.
  A reversal slows to 0 at the Dec rate, then speeds up at the Inc rate. rpmRamp=x sets both; a bare rpmRamp shows M1/M2. A latched driver fault or
  overcurrent trip still cuts that board's drivers immediately.

COMMANDS (type a name alone to read it; settings are not saved, defaults return after a reset)
  <enter> run/stop     sel=1..6 | b | a | d    rpm=60 or just 60    m  p  t  r  h
  Master only: sel=1..6 (3-6 are on slaves)  totalA=30 (total current budget, 0 = off)  m shows slave states
  Standalone: sel=1, 2, b, a, d
  Joystick (master and standalone):
     sel=d      joystick drive mode (the default). Typed rpm= then goes to all motors.
     joy=1|0    joystick on / off. A bare  joy  shows: connected?, Y, age of last message, rx bytes, bad lines
     joyRaw     the last rejected HC-05 line, hex and text (debugging the module)
     joyStale=s optional: a stick held away from centre with no message for s seconds is stopped (0 = off, default)
     drive      shows drive mode, left / right output, X, Y, spin share

HC-05 JOYSTICK
  The app sends "JOYSTICK:<x>,<y>" (-100..100) only while the stick MOVES. The board therefore watches
  the HC-05's STATE pin (high = phone connected) once per 100 ms; if STATE stays low for 0.3 s the
  joystick output goes to 0 (run stays on; moving the stick after reconnecting resumes).
  A half-open Bluetooth link can leave STATE high with nobody there; joyStale= is the optional guard.
  Legacy mode (sel=1..6, b, a): Y sets one speed for the selected motors, full stick = +-rpmMax.
  DRIVE MODE (sel=d): X and Y become a left and a right speed:
      radius   = stick distance from centre 0..1 (after the dead band)      magnitude = rpmMax * radius^joyCurve
      turn     = |X| / (|X| + |Y|)   (0 = straight forward/back, 0.5 = 45 degrees, 1 = sideways)
      spin     = turn^spinCurve      (how far toward a spin on the spot)
      left  = magnitude * ((1 - spin) * dir + spin * pctSpin * side)
      right = magnitude * ((1 - spin) * dir - spin * pctSpin * side)     dir = sign(Y), side = sign(X)
    centre = 0/0;  full forward = both +rpmMax;  full back = both -rpmMax;
    full right = left +rpmMax*pctSpin, right -rpmMax*pctSpin;  full left = the opposite.
  Settings:
      pctSpin   0.3    speed at a full right/left stick, fraction of rpmMax, limited to 0.1..1
      joyCurve  2      radius curve, limited to 1..4 (1 = linear; 2: half radius = 25 % speed; 1.5: 35 %)
      spinCurve 1.2    forward/back to spin blend, limited to 1..4 (2: a 45 degree push = 25 % of the way to a
                       spin; 1.2: 44 %). With 2 it is steepest near sideways: about 10 rpm per degree at 90
                       degrees with rpmMax 150.
      joyDead   5      centre dead band, percent of the radius, 0..30
  The turn measure |X|/(|X|+|Y|) replaces a true angle (no trig on the AVR); it is exact at 0, 45 and 90 degrees.
  Exponents other than 1, 2, 3 use the slow powf on the Mega; check the t timing with the stick moving.

THE VOLTAGE CAP (limitV, default 24 = no cap)
  limitV=12 gives the old 12 V cap:
  The command is capped at 200 of 400 counts, so a lightly loaded 1164046 motor tops out near 93 rpm.
  With rpmMax 150 the top third of the stick travel does nothing (about 93 rpm is the most). A larger rpmMax would leave a
  big dead zone at the end of the stick travel. limitV=24 (typed) or the default lifts the cap.

CURRENT BUDGET
  Each motor gets its own measured current plus an equal share of the headroom left under
  totalA (never below 1 A). Motors stalled together settle at totalA/count each; one stalled
  motor gets what the others leave. The budget only ever LOWERS a motor's own limitA.
  It is a steady-state limit: in the simulation, six motors stalling at the same instant from
  140 rpm drew over 60 A in total for about 170 ms before the limiters took hold. Size the
  supply and fuse for that surge (a slow-blow fuse tolerates it), not only for totalA.

TESTS (sh run_tests.sh, g++ only; takes several minutes)
  link_test, core_test, standalone_drive_test, one_slave_test, autostart_test, system_test, console_test, defaults_test.
  All pass at this baseline. The earlier tests are built from a throw-away copy with limitV 24, limitA 15 and
  rpmMax 150 restored (their full-speed cases need them); defaults_test is built from the sketch as shipped.
  The simulated motor is the 1164046 model only. The sketch has NOT been compiled for the Mega here
  (no AVR toolchain); the Arduino IDE compiled the earlier versions on your side.

HARDWARE RESULTS SO FAR (reported)
  - master + 1 slave with one motor each works; HC-05 joystick works (a loose wire once broke it)
  - task timing with the 4-slice medium task, link and joystick, t command: fast late 424 us / run 724 us,
    medium late 728 us / run 872 us, slow late 84 us / run 564 us, no overruns
  - cutting the master->slave wire was not noticed by the master; fixed with the slave's "no command" flag
    (not re-tested on hardware yet)

STILL TO CHECK ON HARDWARE
  - Drive mode (sel=d) on the machine: feel of joyCurve / spinCurve / pctSpin, direction of a right spin,
    t timing with the stick moving (non-integer curves use powf)
  - Re-test the master->slave cable pull with the new flag; start refused / cleared with r
  - The slaves with their own MotorChannel.h numbers (MOTOR_PN, rpmMax, limitV, limitA)
  - Overcurrent trip and driver fault on the real driver; total current budget under load
  - Analog joysticks (2, later 4, switch-selectable): deferred
  - Per-motor fitting of Ke / R / V0 for the other motors; PID / tau tuning on hardware
  - Stall-release speed overshoot; current limiter accuracy below ~1 A
  - Unverified: return type of getM1CurrentMilliamps() in the Pololu library
  - Sliced tasks never skip periods, so nothing in the sketch may block for many milliseconds.
