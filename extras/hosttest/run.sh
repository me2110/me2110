#!/bin/sh
# Desktop test of the library's input code: sh extras/hosttest/run.sh (from the library folder)
# Builds the real src/*.cpp against a simulated Teensy (pins, the 1 kHz timer, the echo interrupt,
# the LIDAR) and runs it twice: with ME2110_FAST_INPUTS 1 (the default) and 0 (v1.2.0 behavior).
# Needs g++. It checks logic and timing rules, not the hardware: the bench test covers that.
set -e
cd "$(dirname "$0")"
for fast in 1 0; do
  g++ -std=gnu++17 -O1 -D__IMXRT1062__ -DME2110_FAST_INPUTS=$fast -I. -I../../src -include vector -include cstdarg \
    fakes.cpp test.cpp ../../src/me2110.cpp ../../src/me2110_telemetry.cpp ../../src/me2110_sdlog.cpp -o /tmp/me2110_hosttest_$fast
  /tmp/me2110_hosttest_$fast
done
