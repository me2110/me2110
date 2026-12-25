# me2110

Arduino library for the ME2110 Teensy 4.1 driver board at Georgia Tech. One object, `me2110 robot;`, drives both motors and all four MOSFET outputs and reads every sensor and switch on the board.

Current version: **1.3.0**, a draft until its hardware bench test passes. See [CHANGELOG.md](CHANGELOG.md).

## Install

1. Install the Arduino IDE and the Teensy boards package (Teensyduino).
2. Install the Pololu **VL53L0X** library: Tools > Manage Libraries, search "VL53L0X".
3. Download this repository: green **Code** button > **Download ZIP**.
4. In the Arduino IDE: Sketch > Include Library > Add .ZIP Library, then choose the downloaded zip.
5. Select Tools > Board > Teensy > **Teensy 4.1**.

To update, delete the old `me2110` folder from `Documents/Arduino/libraries` and repeat steps 3 and 4.

## Quick start

```cpp
#include <me2110.h>

me2110 robot;

void setup() {
  robot.competitionMode(true);   // outputs run only while the track circuit is closed
  robot.debounceInputs(15);      // a switch must hold steady 15 ms to count
}

void loop() {
  if (robot.readButton(4) == 1) robot.moveMotor(1, 1, 200);   // Motor 1 forward
  else robot.moveMotor(1, 1, 0);                               // Motor 1 stopped
}
```

## Functions

| Function | Returns | Purpose |
|---|---|---|
| `moveMotor(mot, dir, spd)` | | Motor 1 or 2, direction 1 forward or 2 reverse, speed 0 to 255 |
| `digital(pin, io)` | | MOSFET output 1 to 4, on (1) or off (0) |
| `readButton(pin)` | 0 or 1 | Switch input 1 to 9. Input 1 is the track circuit |
| `trackCircuit()` | 0 or 1 | Same as `readButton(1)` |
| `debounceInputs(ms)` | | Debounce window for `readButton()`. 0 turns it off |
| `competitionMode(on)` | | Safety gate: outputs run only while the track is closed |
| `readPOT()` | 0 to 1023 | Potentiometer |
| `readUltrasonic()` | cm, or -1 | Ultrasonic distance. -1 means no echo |
| `ultrasonicReady()` | true or false | True once for each new ultrasonic measurement, a missed echo included |
| `readLIDAR()` | mm, or -1 | VL53L0X distance. -1 means no reading |
| `lidarReady()` | true or false | True once for each new LIDAR measurement, a failed one included |
| `doEncoder()` | | Call from the D2 and D3 interrupt handler |
| `encoderCount()`, `encoderDir()` | | Encoder position and last direction |
| `telemetry(on)` | | Let the Logic Sandbox show the running robot over USB |
| `watch("name", variable)` | | Show a global number, bool or enum in the sandbox, up to 16 |
| `sdLogging()` | true or false | True while a session is being logged to the SD card |

The comments in [src/me2110.h](src/me2110.h) give the pin map and the full behavior of every function.

## Examples

File > Examples > me2110 in the Arduino IDE:

- **ME2110_Actuator_and_Inputs**, **ME2110_Encoder_Test**, **ME2110_LIDAR_Test**, **ME2110_Potentiometer_Test**, **ME2110_Ultrasonic_Test**: kit checks, one per part of the board
- **me2110_BenchTest**: every library function, run one at a time from the Serial Monitor
- **me2110_Telemetry**: a bumper-stop drive set up for live viewing in the Logic Sandbox
- **Inputs_Bench**, **SD_Pulse_Count**: v1.3.0 bench test sketches for the switches, range sensors and SD card logging

## Live telemetry

Add `robot.telemetry(true);` to `setup()`, and `robot.watch("name", variable);` for each state or variable to see. Upload, close the Arduino IDE Serial Monitor, then press **Connect Teensy** on the Hardware tab of the Logic Sandbox's Analysis page (Chrome or Edge on a computer). Nothing is sent until the sandbox asks, so the same sketch runs unchanged on the competition track.

## Inputs and loop speed

Since v1.3.0 no input call holds up `loop()`. `readUltrasonic()` and `readLIDAR()` return the latest finished measurement (a new one about every 60 ms and 33 ms). With `robot.debounceInputs(15)` in `setup()`, the switches are filtered once per millisecond in a timer, and a press that comes and goes between two `readButton()` calls is still reported once. See `CHANGELOG.md` for the rules.

`loop()` passes many times between measurements, so most reads repeat the last value. To average readings or count missed echoes, act once per measurement:

```cpp
if (robot.ultrasonicReady()) {
  int d = robot.readUltrasonic();   // a new measurement, or -1 for a missed echo
  // add d to the average, or count the miss
}
```

`lidarReady()` does the same for the LIDAR. A sketch that only compares the latest distance with a threshold does not need the check.

## SD card logging

Put a FAT32 microSD card (32 GB or less) in the Teensy 4.1's built-in slot before power-up. The library logs every session to `RUN_0001.TXT`, `RUN_0002.TXT`, and so on, with no sketch change. Move the card to a computer and press **Open SD log** on the Hardware tab of the Logic Sandbox. `robot.telemetry(true)` and `robot.watch()` add the build stamp and named variables, as they do for USB. Writes never wait on the card, so loop timing is unchanged. See `CHANGELOG.md` for details.

## Testing the library

The [bench test runner](https://me2110.martinjacobson.com/me2110-bench/) holds the procedure that proves out a release on real hardware, v1.3.0 included. It prompts each step, checks most results over USB and records them. [extras/test-protocol](extras/test-protocol) keeps the earlier v1.1.0 procedure for reference.

## Logic Sandbox

[me2110-logic-sandbox](https://me2110.martinjacobson.com/me2110-logic-sandbox/) runs sketches that use this library in a web browser, with a model of the v1.3.0 behavior. It checks code logic before anything is wired.

## License

MIT. See [LICENSE](LICENSE).
