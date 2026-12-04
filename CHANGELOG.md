# me2110 library changelog

## 1.2.0

### Telemetry for the Logic Sandbox
- `robot.telemetry(true)` in `setup()` lets the ME2110 Logic Sandbox show the running robot live over USB: commanded outputs, the competition gate, the track circuit, the inputs the sketch has read, the encoder, and watched variables.
- `robot.watch("name", variable)` registers up to 16 global numbers, bools or enums. Enums appear in the sandbox by member name when the sketch is loaded there. Passing a String, array or struct stops the build with a plain message.
- Nothing is sent until the sandbox asks for it. A sketch with telemetry on and no sandbox connected behaves as 1.1.0, apart from one check per library call.
- Never waits on USB: a frame that does not fit is dropped and counted. Never reads a sensor: snapshots report the values the sketch last read. Streaming stops on its own when the sandbox disconnects or the cable is pulled.
- Data goes out during library calls. A sketch stuck in `delay()` or a long `while` sends nothing, which the sandbox reports as blocked.
- The hello frame carries the sketch's build time, so the sandbox can confirm the latest upload is running.
- `src/me2110_config.h`: set `ME2110_TELEMETRY` to 0 for a build where `telemetry()` and `watch()` compile to nothing.
- New example: `me2110_Telemetry`.
- Wire protocol version 1, as described in the ME2110 Telemetry Architecture v0.4. Frames are formatted in a 512-byte buffer (the draft said 256) so a snapshot with 16 watches fits.

### Unchanged
- Every output, input and timing behavior of 1.1.0. Sketches that do not call `telemetry(true)` run exactly as before.

## 1.1.0

### Packaging
- `library.properties` lists `architectures=avr`. The Teensy boards package registers its architecture as `avr` (`teensy:avr`), so the earlier `architectures=teensy` produced the warning "library me2110 claims to run on teensy architecture(s) and may be incompatible with your current board which runs on avr architecture(s)" even with Teensy 4.1 selected.
- `me2110.h` stops the build with a clear message on any board without the Teensy 4.x processor (IMXRT1062).

### Competition mode is now a true enable gate
- Works like a relay in series with every output: driven output = commanded output AND track active.
- Track open for 20 ms: all motors coast and all MOSFETs go LOW automatically, even if the sketch never writes that output again.
- Track closed for 20 ms: every output returns to its last commanded state. A brief contact dropout causes a short pause, not a dead robot.
- The 20 ms filter is fixed and independent of `debounceInputs()`. Flickers shorter than 20 ms do not interrupt outputs.
- Competition mode starts blocked and opens only after the track has read active for 20 ms.
- Uses one IntervalTimer (1 kHz poll of D37), leaving three for student code. If no timer is free, the gate updates inside `moveMotor()`, `digital()` and `trackCircuit()` calls instead.
- `competitionMode(false)` stops the timer and passes all commanded outputs through.

### Debounce no longer returns stale values
- If an input has not been read for longer than the debounce window, or has never been read, the next `readButton()` resyncs to the raw value.
- Fixes switches read only in certain states (e.g. a deploy switch on the second match) and single reads in `setup()`.
- Chatter shorter than the window is still rejected.

### Argument handling
- `digital(pin, io)` with `pin` outside 1..4 now has no effect. v1.0 silently drove MOSFET 1.

### Unchanged
- Public API, pin map and all sensor functions.
- `readButton(1)` / `trackCircuit()` still report the track using the sketch's own debounce setting.
