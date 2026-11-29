#!/bin/sh
# Host-side simulation of the MotorCore sketch (no Arduino needed). Needs g++.
# Run from this folder:  sh run_tests.sh
set -e
cd "$(dirname "$0")"
g++ -std=c++14 -O1 -Wall -Istub -I../MotorCore -I../libraries/SliceScheduler/src \
  core_test.cpp orig_wrap.cpp ../MotorCore/MotorChannel.cpp ../MotorCore/PID.cpp \
  ../libraries/SliceScheduler/src/SliceScheduler.cpp -o core_test
./core_test
