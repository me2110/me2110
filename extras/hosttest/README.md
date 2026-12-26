# Desktop test for the me2110 library

`sh extras/hosttest/run.sh` builds the library's own source files against a simulated Teensy and checks the input code added in v1.3.0:

- timer-sampled switches: a short closure between two reads is counted, bounce is ignored, a closure while the sketch is not reading is not reported late
- `readUltrasonic()` and `readLIDAR()`: the first read waits for a measurement, later reads return at once, a lost sensor reads -1 and a LIDAR recovers when plugged back in
- telemetry: a watched number is limited to one event per 20 ms and its final value arrives, enums and bools send every change, and a library call from an interrupt never writes to USB or looks for the card, and its output change is reported by the next call

The headers in this folder stand in for the Teensy core, SD and the VL53L0X driver. They are used only by this test. The Arduino IDE does not compile anything in `extras/`.

This test proves the logic. It does not prove timing or wiring on real hardware. Use the bench test protocol for that.
