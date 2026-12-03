#ifndef ME2110_H
#define ME2110_H
#include "Arduino.h"

// The Teensy boards package names its architecture "avr" (teensy:avr), so library.properties
// lists avr. That also matches an Arduino Uno, so this check stops a build for any other board
// with a clear message instead of a page of unrelated errors.
#if !defined(__IMXRT1062__)  // the Teensy 4.x processor; defined by the Teensy core for 4.0 and 4.1
#error "The me2110 library runs on the Teensy 4.1 only. Select Tools > Board > Teensy > Teensy 4.1."
#endif

// Pull in the VL53L0X (LIDAR) dependency at the public header level so the
// Arduino library-discovery pass (which scans .ino files for #includes,
// then their transitive includes) finds it and adds it to the include
// path. Without this, including only "me2110.h" from a sketch would leave
// the builder unaware of the Pololu library even when it's installed.
//
// If you see "VL53L0X.h: No such file or directory" when compiling, the
// Pololu VL53L0X library isn't installed. Install it via Arduino Library
// Manager: Tools -> Manage Libraries -> search "VL53L0X" by Pololu.
#include <VL53L0X.h>

// ----------------------------------------------------------------------------
// me2110: Teensy 4.1 driver-board interface library for ME2110.
//          Public API mirrors the legacy myDuino library so existing student
//          code requires minimal changes. Pin mapping follows the new ME2110
//          driver board.
//
// ----------------------------------------------------------------------------
// PIN MAP (Teensy 4.1 -> ME2110 driver board)
// ----------------------------------------------------------------------------
//
//   Digital outputs (MOSFET drivers, via digital(pin, io)):
//     digital(1) -> D7
//     digital(2) -> D6
//     digital(3) -> D5
//     digital(4) -> D4
//
//   Motor 1 (L298): EN=D33, IN1=D32, IN2=D28, activity LED=D23
//   Motor 2 (L298): EN=D29, IN3=D31, IN4=D30, activity LED=D22
//
//   Encoder: A=D2, B=D3 (also exposed as readButton(2)/(3); see below)
//
//   Ultrasonic (RCWL-1601): TRIG=D34, ECHO=D35
//
//   Potentiometer: A2
//
//   Time-of-flight LIDAR (VL53L0X, I2C): SDA=A4, SCL=A5  (default Wire bus)
//
//   Digital inputs (readButton(pin)):
//     readButton(1) -> D37  (track activation circuit; also trackCircuit())
//     readButton(2) -> D2   (encoder A channel)
//     readButton(3) -> D3   (encoder B channel)
//     readButton(4) -> D27  (SPI1 SCK1)
//     readButton(5) -> D26  (SPI1 MOSI1)
//     readButton(6) -> D1   (SPI1 MISO1)
//     readButton(7) -> D0   (SPI1 CS1)
//     readButton(8) -> A0   (emergency / analog-threshold input)
//     readButton(9) -> A1   (emergency / analog-threshold input)
//
//   Dual-purpose pins:
//     readButton(2)/(3) share D2/D3 with the encoder, and readButton(4..7)
//     share D27/D26/D1/D0 with hardware SPI1 (connector #8). The library
//     configures these as plain digital inputs in its constructor, so
//     readButton() works out of the box. If a sketch needs the alternate
//     function, it just takes over the pins like any other Arduino sketch
//     would:
//       - Encoder: attachInterrupt() on D2/D3 and call doEncoder(); after
//         that, readButton(2)/(3) returns whatever the encoder lines look
//         like at the moment of the read (i.e. not useful as buttons).
//       - SPI1: call SPI1.begin() and use D26/D1/D27 as MOSI/MISO/SCK
//         (with D0 as CS, or any other pin you prefer for chip-select);
//         after that, readButton(4..7) becomes meaningless for the same
//         reason. Picking one role or the other is the student's call.
//         Note: this is SPI1, not the default SPI (SPI0) — use SPI1.begin()
//         and pass &SPI1 to any sensor library that takes a bus argument.
//
//   NOTE on readButton(8) and readButton(9):
//     A0 and A1 are wired to the analog input subsystem and are intended
//     for analog-threshold ("emergency") inputs rather than reliable
//     clean digital reads. They are still exposed through readButton()
//     for convenience, but for production use prefer readButton(1..7).
//
// ----------------------------------------------------------------------------
// Motor activity indicators:
//   - D23 lights solid when Motor 1 is running forward, blinks (~5 Hz) when
//     running in reverse, and is off when Motor 1 is stopped.
//   - D22 does the same for Motor 2.
//   NOTE: For the reverse-blink to actually toggle visibly, moveMotor() must
//   be called repeatedly (e.g. every loop iteration) while the motor is in
//   reverse, since the toggle happens inside moveMotor().
//
// Competition mode (optional safety gate, v1.1.0):
//   Enable in setup() with robot.competitionMode(true). The gate acts like a
//   relay in series with every output (both motors, all four MOSFETs):
//
//     driven output = output commanded by the sketch AND track active
//
//   - Track opens:  all motors coast and all MOSFETs go LOW within ~20 ms,
//                   automatically, no matter what the sketch is doing.
//   - Track closes: every output returns to the state the sketch last
//                   commanded. A brief contact dropout causes a short pause,
//                   not a dead robot.
//   - The track must hold a new state for 20 ms before the gate changes.
//     This filter is fixed and independent of debounceInputs().
//   - Sketch logic, timers and inputs are never affected. An output left
//     commanded ON turns back on whenever the track closes, including at the
//     start of the next match.
//   - Uses one of the Teensy 4.1's four IntervalTimers (polls D37 at 1 kHz).
//     If no timer is free, the gate falls back to updating inside
//     moveMotor(), digital() and trackCircuit() calls.
//
// Input debounce (optional, v1.1.0):
//   robot.debounceInputs(ms) filters readButton(). If an input has not been
//   read for longer than the window, the next read resyncs to the current
//   raw value instead of returning a stale state from earlier in the run.
//
// LIDAR (VL53L0X time-of-flight, I2C):
//   robot.readLIDAR() returns distance in millimeters (single-shot).
//   On the first call the sensor is auto-initialized on the default Wire
//   bus. Returns -1 on init failure or read timeout. Typical range is
//   ~30..1200 mm; effective max depends on target reflectivity / ambient.
// ----------------------------------------------------------------------------

class me2110
{
public:
    explicit me2110(int unused = 0);

    // DIGITAL OUTPUTS (MOSFETs 1..4)
    void digital(int pin, int io);

    // ANALOG INPUTS
    int  readPOT();

    // ULTRASONIC SENSOR (RCWL-1601)
    // Returns distance in centimeters from a single trigger/echo cycle.
    // Returns -1 if the echo times out (no target within range).
    int  readUltrasonic();

    // TIME-OF-FLIGHT LIDAR (VL53L0X over I2C, default Wire bus)
    // Returns distance in millimeters from a single-shot measurement.
    // On first call the sensor is initialized automatically. Returns -1
    // if initialization fails or the read times out.
    int  readLIDAR();

    // DIGITAL INPUTS
    int  readButton(int pin);

    // Convenience alias for readButton(1): the track activation circuit.
    // Returns 1 when the track is active (circuit shorted), 0 otherwise.
    int  trackCircuit();

    // INPUT DEBOUNCE (optional)
    // Set the debounce window in milliseconds applied inside readButton().
    // Pass 0 to disable (default, raw reads). When set, readButton() reports
    // a new state only after the raw reading holds steady for the window.
    // An input not read for longer than the window resyncs to its raw value
    // on the next read, so switches polled only in certain states never
    // return stale values.
    void debounceInputs(unsigned long ms);

    // COMPETITION MODE (safety gate)
    // When enabled, outputs are driven only while the track activation
    // circuit is active (20 ms filtered). Track open: motors coast, MOSFETs
    // LOW. Track closed: outputs restore to the last commanded state.
    // Off by default.
    void competitionMode(bool enabled);
    bool competitionMode();

    // MOTORS (DC, direction + PWM speed via L298)
    //   mot: 1 or 2
    //   dir: 1 = forward, 2 = reverse
    //   spd: 0..255 (PWM duty)
    //
    // Arguments are sanitized before any pin is driven:
    //   - mot outside 1..2: the call returns with no effect.
    //   - dir outside 1..2: treated as a stop request (motor coasts).
    //   - spd outside 0..255: clamped into range.
    void moveMotor(int mot, int dir, int spd);

    // ENCODER (quadrature; intended to be driven by attachInterrupt() in the
    // student sketch, exactly as in the legacy myDuino workflow.)
    //
    // Example wiring in the sketch:
    //
    //     me2110 robot;
    //     void encHandler() { robot.doEncoder(); }
    //
    //     void setup() {
    //         attachInterrupt(digitalPinToInterrupt(2), encHandler, CHANGE);
    //         attachInterrupt(digitalPinToInterrupt(3), encHandler, CHANGE);
    //     }
    //
    // On Teensy 4.1 every digital pin supports interrupts, so D2 and D3 work.
    void doEncoder();
    int  encoderCount();
    int  encoderDir();

private:
    // Motor driver pins (ENx are PWM, INx are digital direction)
    int _m1EN, _m1IN1, _m1IN2;
    int _m2EN, _m2IN3, _m2IN4;

    // Motor activity LEDs (baked-in: D23 = motor 1, D22 = motor 2)
    int _m1LED, _m2LED;

    // Reverse-blink state for motor LEDs
    volatile bool _m1BlinkOn, _m2BlinkOn;
    unsigned long _m1BlinkLastMs, _m2BlinkLastMs;

    // General-purpose digital outputs (MOSFETs)
    int _digi1, _digi2, _digi3, _digi4;

    // Encoder pins
    int _encA, _encB;

    // Inputs
    int _trackIn;   // interface to track (used as readButton(1))
    int _potPin;    // potentiometer (analog)
    int _sckPin;    // SPI SCK  repurposed as digital input  (readButton(4))
    int _mosiPin;   // SPI MOSI repurposed as digital input  (readButton(5))
    int _misoPin;   // SPI MISO repurposed as digital input  (readButton(6))
    int _csPin;     // SPI CS   repurposed as digital input  (readButton(7))
    int _a0Pin;     // analog/emergency digital input on A0  (readButton(8))
    int _a1Pin;     // analog/emergency digital input on A1  (readButton(9))

    // Input debounce state, indexed by readButton pin number 1..9
    // (index 0 unused). _debounceMs == 0 disables debouncing.
    unsigned long _debounceMs;
    int           _btnStableState[10];
    int           _btnLastReading[10];
    unsigned long _btnLastChange[10];
    unsigned long _btnLastCall[10];   // last readButton() call per input
    bool          _btnEverRead[10];   // false until the first read

    // Ultrasonic pins
    int _ultraTrig;
    int _ultraEcho;

    // LIDAR (VL53L0X) lazy-init state. Sensor instance lives in me2110.cpp
    // to keep the VL53L0X library out of this header.
    bool _lidarInit;
    bool _lidarReady;

    // Competition mode state. _gateOpen == true means outputs pass through.
    // Shared with the IntervalTimer ISR, so volatile.
    volatile bool _compMode;
    volatile bool _gateOpen;
    volatile bool _gateCandidate;          // last raw track reading seen
    volatile unsigned long _gateCandidateSince;
    bool _gateTimerRunning;

    // Commanded (requested) output state. The gate decides whether each
    // request is actually driven. Index 1..4 MOSFETs, 1..2 motors.
    volatile int _reqDigi[5];
    volatile int _reqMotDir[3];
    volatile int _reqMotSpd[3];

    // Internal: sample the track pin and update the gate (20 ms filter).
    // Called from the IntervalTimer ISR, or from output calls as fallback.
    void updateGate();

    // Internal: drive pins from requested state and gate state.
    void applyDigital(int pin);
    void applyMotor(int mot);
    void applyAllOutputs();

    friend void me2110_gateISR();

    // Encoder state
    volatile long _encCount;
    volatile int  _encDir;
    int _aState, _aLastState;
    int _bState, _bLastState;

    // helpers
    static int clamp255(int v) { return (v < 0) ? 0 : (v > 255 ? 255 : v); }
};

#endif // ME2110_H
