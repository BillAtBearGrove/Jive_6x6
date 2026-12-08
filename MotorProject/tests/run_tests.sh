#!/bin/sh
# Host-side simulations (no Arduino needed, g++ only). Run from this folder:  sh run_tests.sh
#   link_test             the MotorLink code: framing, CRC, rejection, timeout, fuzzing
#   core_test             one board (standalone): motor control, limiter, trip, serial commands, scheduler
#   standalone_drive_test standalone board: drive mode (sel=d), the joystick, left/right, failsafe, help text
#   one_slave_test        master + ONE slave: link faults in both directions, joystick (legacy Y and drive mode)
#   autostart_test        START_RUNNING / START_IN_DRIVE: waits for the slaves, never faults while waiting
#   system_test           master + TWO slaves over simulated cables: driving, faults, cable pulls, noisy links,
#                         shared current budget, drive mode on all six, slaves have no joystick. A few minutes.
#   console_test          standalone with CONSOLE_BT 1: second HC-05 on Serial1 takes commands, mirrors output, failsafe
#   defaults_test         the sketch exactly as it ships (rpmMax 100, limitV 12 V, limitA 6 A): what the 12 V
#                         cap does to the joystick range
# Everything is compiled from the MotorCore folder (its src/ folder is what the Arduino IDE builds).
# The simulated motor is the 1164046 model, so only MOTOR_PN 1164046 can be tested here.
#
# The older tests were written with limitV 24 V, limitA 15 A, rpmMax 150, PID gains 0.1 / 0.1 / 0.4, limiter gain 0.5, iTau 30 ms, trip 25 A, ramp 312.5 both ways rpm ramp 200 both ways pidRate 0.001 and iForget 0.005 tau 1.6 (full-speed cases). They are built
# from a throw-away copy of MotorCore with just those default numbers put back (tests/.build, deleted
# afterwards). defaults_test is built from the untouched sketch.
set -e
cd "$(dirname "$0")"
SRC=../MotorCore
rm -rf .build && mkdir .build && cp -r $SRC .build/MotorCore
sed -i '/float limitV  = /s/[0-9.]*f;/24.0f;/; /float currentLimitA = /s/[0-9.]*f;/15.0f;/; /float rpmMax  = /s/[0-9.]*f;/150.0f;/; /float Kp = /s/[0-9.]*f;/0.1f;/; /float Ki = /s/[0-9.]*f;/0.1f;/; /float Kd = /s/[0-9.]*f;/0.4f;/; /float limGain       = /s/[0-9.]*f;/0.5f;/; /float ampsFastTauS  = /s/[0-9.]*f;/0.03f;/; /float tripAmps  = /s/[0-9.]*f;/25.0f;/; /float rampIncCountsPerSec = /s/[0-9.]*f;/312.5f;/; /float rampDecCountsPerSec = /s/[0-9.]*f;/312.5f;/; /float rpmRampIncPerSec = /s/[0-9.]*f;/200.0f;/; /float rpmRampDecPerSec = /s/[0-9.]*f;/200.0f;/; /float pidRateLim = /s/[0-9.]*f;/0.001f;/; /float iForget = /s/[0-9.]*f;/0.005f;/; /float ffRI = /s/[0-9.]*f;/0.0f;/; /float currentTauS  *= /s/[0-9.]*f;/1.6f;/' .build/MotorCore/src/MotorChannel.h
sed -i 's/#define MOTOR_PN 1165865/#define MOTOR_PN 1164046/' .build/MotorCore/src/MotorChannel.h
sed -i 's/^uint8_t iBurst = 32;/uint8_t iBurst = 1;/; /^float    joyCurve  = /s/[0-9.]*f;/1.5f;/; /^float    spinCurve = /s/[0-9.]*f;/1.2f;/' .build/MotorCore/MotorCore.ino

build_run() {   # $1 = MotorCore folder to build from, $2 = test name, $3.. = its source files
  SK=$1; N=$2; shift 2
  MC="$SK/src/MotorChannel.cpp $SK/src/PID.cpp"
  LIB="$SK/src/SliceScheduler/SliceScheduler.cpp $SK/src/MotorLink/MotorLink.cpp"
  echo "#### $N"
  g++ -std=c++14 -O1 -Wall -Wno-unused-function -Wno-unused-variable -Istub -I$SK "$@" $MC $LIB -o .build/$N
  ./.build/$N | tail -3
}
T=.build/MotorCore
echo "#### link_test"; g++ -std=c++14 -O1 -Wall -Istub -I$T link_test.cpp $T/src/MotorLink/MotorLink.cpp -o .build/link_test && ./.build/link_test | tail -3
build_run $T core_test core_test.cpp orig_wrap.cpp
build_run $T standalone_drive_test standalone_drive_test.cpp
build_run $T one_slave_test one_slave_test.cpp
build_run $T autostart_test autostart_test.cpp
build_run $T system_test system_test.cpp
build_run $T console_test console_test.cpp
build_run $SRC pid_plot_test pid_plot_test.cpp
build_run $SRC defaults_test defaults_test.cpp
rm -rf .build
