# me2110 library changelog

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
