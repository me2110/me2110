# me2110 library changelog

## 1.3.0 (draft, bench test pending)

### SD card logging
- With a microSD card in the Teensy 4.1's built-in slot at power-up, the library logs the session to `RUN_0001.TXT`, `RUN_0002.TXT`, ... on the card. No sketch change is needed. No card: nothing changes.
- The file holds the same frames telemetry sends over USB (wire protocol 1). The Logic Sandbox opens it with **Open SD log** on the Hardware tab and plots it like a USB recording.
- Card writes never wait on the card. Frames go to a 32 KB RAM buffer, and one 512-byte sector is written per library call, only when the card reports idle. The file is preallocated as one contiguous block and never synced during a session, so the card stays in one continuous write. A full buffer drops frames and counts them, and the robot keeps running.
- Power can be cut at any time. Data reaches the card within about 0.2 s. The reserved space is erased at open, and the next power-up trims the previous file to its data.
- Lines starting `RS#sd` exist only on the card: the open record (mount and erase times, file name) and a line every 5 s with sector count, longest sector write, busy count, buffer overruns, buffer high-water mark and longest gap between library calls. The sandbox shows these on the Hardware tab and never plots them.
- The card is checked once, in the first library call after power-up. `robot.sdLogging()` returns true while logging and also forces the check.
- exFAT cards (most 64 GB and larger) are refused with a Serial message, because exFAT keeps no record of written data until a sync. Use FAT32 cards of 32 GB or less.
- Serial.print() text is not logged.
- `src/me2110_config.h`: `ME2110_SDLOG` (default 1), `ME2110_SDLOG_MS` (snapshot period, default 50), `ME2110_SDLOG_PREALLOC` (default 16 MB, about 90 minutes). `ME2110_TELEMETRY 0` also turns SD logging off.

### Inputs that do not hold up loop()
- **Switches are sampled in a timer.** With `debounceInputs(ms)` set, the library reads every switch input once per millisecond in the same IntervalTimer competition mode uses, and accepts a new state after it has held for more than `ms`. The filter no longer depends on how fast `loop()` runs. Before, the filter ran inside `readButton()`, so a loop slower than the window turned it off without notice.
- **Short closures are not lost.** A closure that is accepted and then ends between two `readButton()` calls is reported once, starting at the next call, while the sketch is polling that input (its last read was within 200 ms). A closure from a time when the sketch was not reading the input is never reported late. The report lasts one debounce window, so a second read of the same input in one pass of `loop()` does not miss it, `trackCircuit()` and `readButton(1)` included.
- A closure shorter than the window is still ignored as bounce. With the course's usual window of 15, a closure must last 16 ms or longer to count. The window is limited to 1000 ms.
- `debounceInputs(0)`, the default, is unchanged: `readButton()` returns the pin as it reads at that instant.
- **`readUltrasonic()` does not wait for the echo.** A pin interrupt times the echo. While the sketch keeps calling, the sensor is pinged about every 60 ms and the call returns the latest finished measurement in microseconds. Before, each call waited up to 30 ms.
- **`readLIDAR()` does not wait for the sensor.** The VL53L0X runs in continuous mode, about one measurement every 33 ms, and the call returns the latest one. It checks the sensor for a new measurement at most every 5 ms. Before, each call waited about 33 ms.
- The first read of either sensor, and the first after a pause of more than 200 ms, waits for a fresh measurement, so a sketch that reads a sensor once gets a current value.
- Reads closer together than one measurement return the same value. Code that averages several reads in a row now averages copies. The same applies to code that counts missed echoes.
- **New: `ultrasonicReady()` and `lidarReady()`.** Each returns true once for every new measurement, a miss (-1) included, so a sketch can average or count misses once per measurement: `if (robot.ultrasonicReady()) { int d = robot.readUltrasonic(); ... }`. The check keeps the sensor measuring by itself and follows the 200 ms rule above. A read does not clear it, and a second check in the same pass returns false. While a sensor is unplugged, misses arrive at the normal measurement rate. With `ME2110_FAST_INPUTS 0` both always return true, because each read makes its own measurement.
- The ultrasonic ECHO pin has a pull-down, so an unplugged sensor reads -1 instead of noise.
- A LIDAR that fails to start or stops answering reads -1 and is started again once per second. Before, a failed start lasted until power was cycled.
- `src/me2110_config.h`: `ME2110_FAST_INPUTS 0` restores the v1.2.0 behavior of all three, for comparison on the bench.
- `extras/hosttest`: a desktop test that runs the library source against a simulated Teensy.

### Competition mode
- `competitionMode(true)` has no effect when competition mode is already on. Before, each call closed the gate and restarted its 20 ms filter, so a sketch that called it on every pass of `loop()` never drove an output.

### Telemetry and logging safeguards
- Telemetry and SD logging never run inside an interrupt handler or IntervalTimer callback, the first check for a card included, so a slow card cannot hold up the competition gate from there. A library call made in one still does its work, and the next library call from `loop()` reports the output change. A sketch that calls the library only from interrupts is not logged.
- A watched number (`robot.watch()`) is reported at most every 20 ms, and its latest value always follows. Before, a number that changed on every pass of `loop()` could fill the SD log in about a minute. Enums and bools are still reported on every change, so use an enum for a state variable: an `int` state that lasts less than 20 ms may not appear.

### Other
- `ME2110_VERSION` in `me2110_config.h` replaces the hard-coded version string in the telemetry hello.
- Snapshot and hello formatting are now shared by the USB and SD paths, so the two cannot drift apart.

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
