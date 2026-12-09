#ifndef ME2110_CONFIG_H
#define ME2110_CONFIG_H

// Library build options. Edit this file in the installed library folder, not in a sketch:
// the Arduino IDE compiles library sources separately, so a #define in the sketch does not
// reach them.

// Library version, reported in the telemetry hello. Keep in step with library.properties.
#define ME2110_VERSION "1.3.0"

// ME2110_FAST_INPUTS
//   1 (default): inputs that never hold up loop() (v1.3.0).
//                - debounceInputs() filters the switches in a 1 kHz timer, so the filter no
//                  longer depends on how fast loop() runs, and a closure that starts and ends
//                  between two readButton() calls is still reported once.
//                - readUltrasonic() and readLIDAR() return the latest finished measurement
//                  without waiting for the sensor.
//   0          : the v1.2.0 behavior, for comparison on the bench: debounce runs inside
//                readButton(), readUltrasonic() waits up to 30 ms for the echo and readLIDAR()
//                waits about 33 ms for each measurement.
#ifndef ME2110_FAST_INPUTS
#define ME2110_FAST_INPUTS 1
#endif

// ME2110_TELEMETRY
//   1 (default): robot.telemetry() and robot.watch() stream data to the ME2110 Logic Sandbox
//                after the sandbox asks for it over USB.
//   0          : both functions compile to nothing, for a telemetry-free build. Sketches that
//                call them still compile unchanged. Also turns SD logging off.
#ifndef ME2110_TELEMETRY
#define ME2110_TELEMETRY 1
#endif

// ME2110_SDLOG
//   1 (default): with a card in the Teensy 4.1's built-in SD slot at power-up, every library
//                session is logged to RUN_nnnn.TXT on the card, in the same frames the Logic
//                Sandbox receives over USB. No card: nothing changes.
//   0          : no SD code in the build.
#ifndef ME2110_SDLOG
#define ME2110_SDLOG 1
#endif
#if !ME2110_TELEMETRY
#undef ME2110_SDLOG
#define ME2110_SDLOG 0
#endif

// Snapshot period on the card, ms. 50 matches what the Logic Sandbox requests over USB.
#ifndef ME2110_SDLOG_MS
#define ME2110_SDLOG_MS 50
#endif

// Space reserved on the card for each file, bytes. 16 MB holds about 90 minutes of logging.
// Unused space is returned to the card at the next power-up.
#ifndef ME2110_SDLOG_PREALLOC
#define ME2110_SDLOG_PREALLOC (16UL * 1024UL * 1024UL)
#endif

#endif // ME2110_CONFIG_H
