#!/bin/sh
# Host-side simulations (no Arduino needed, g++ only). Run from this folder:  sh run_tests.sh
#   link_test    the MotorLink code: framing, CRC, rejection, timeout, fuzzing
#   core_test    one board (ROLE_STANDALONE): motor control, limiter, trip, serial commands, scheduler
#   system_test  master + two slaves together over simulated cables: driving, faults, cable pulls,
#                noisy links, shared current budget. Takes about a minute.
# Everything is compiled from the MotorCore folder only (everything under src/),
# which is what the Arduino IDE builds. The simulation does not use the Mega's real compiler or
# the Pololu library (a stand-in is in tests/stub).
set -e
cd "$(dirname "$0")"
SK=../MotorCore
INC="-Istub -I$SK"
MC="$SK/src/MotorChannel.cpp $SK/src/PID.cpp"
LIB="$SK/src/SliceScheduler/SliceScheduler.cpp $SK/src/MotorLink/MotorLink.cpp"
echo "#### link_test";   g++ -std=c++14 -O1 -Wall $INC link_test.cpp $SK/src/MotorLink/MotorLink.cpp -o link_test && ./link_test | tail -3
echo "#### core_test";   g++ -std=c++14 -O1 -Wall $INC core_test.cpp orig_wrap.cpp $MC $LIB -o core_test && ./core_test | tail -3
echo "#### system_test"; g++ -std=c++14 -O1 -Wall -Wno-unused-function $INC system_test.cpp $MC $LIB -o system_test && ./system_test | tail -3
