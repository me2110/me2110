#ifndef ME2110_CONFIG_H
#define ME2110_CONFIG_H

// Library build options. Edit this file in the installed library folder, not in a sketch:
// the Arduino IDE compiles library sources separately, so a #define in the sketch does not
// reach them.
//
// ME2110_TELEMETRY
//   1 (default): robot.telemetry() and robot.watch() stream data to the ME2110 Logic Sandbox
//                after the sandbox asks for it over USB.
//   0          : both functions compile to nothing, for a telemetry-free build. Sketches that
//                call them still compile unchanged.
#ifndef ME2110_TELEMETRY
#define ME2110_TELEMETRY 1
#endif

#endif // ME2110_CONFIG_H
