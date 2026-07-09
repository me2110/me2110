#include "Arduino.h"
#include <Wire.h>
#include "me2110.h"

// Static VL53L0X instance. Kept here (not in the header) so that user code
// and the header don't need to know about the VL53L0X library.
static VL53L0X _vl53l0x;

// Teensy 4.1 pin mapping (per new ME2110 driver board)
static constexpr int PIN_TRACK_IN  = 37;    // D37 — track activation circuit

// DC motors
static constexpr int PIN_M1_EN  = 33;       // EN1 – D33
static constexpr int PIN_M1_IN1 = 32;       // IN1 – D32
static constexpr int PIN_M1_IN2 = 28;       // IN2 – D28

static constexpr int PIN_M2_EN  = 29;       // EN2 – D29
static constexpr int PIN_M2_IN3 = 31;       // IN3 – D31
static constexpr int PIN_M2_IN4 = 30;       // IN4 – D30

// Motor activity LEDs (baked-in)
static constexpr int PIN_M1_LED = 23;       // motor 1 LED
static constexpr int PIN_M2_LED = 22;       // motor 2 LED

// MOSFET drivers (robot.digital 1..4)
static constexpr int PIN_DIGI1 = 7;         // D7
static constexpr int PIN_DIGI2 = 6;         // D6
static constexpr int PIN_DIGI3 = 5;         // D5
static constexpr int PIN_DIGI4 = 4;         // D4

// Encoder
static constexpr int PIN_ENC_A = 2;         // D2
static constexpr int PIN_ENC_B = 3;         // D3

// Ultrasonic (RCWL-1601)
static constexpr int PIN_US_TRIG = 34;      // D34
static constexpr int PIN_US_ECHO = 35;      // D35

// Digital-input expansion pins exposed through readButton(4..7).
// These are the Teensy 4.1 SPI1 pins, broken out on connector #8 of the
// ME2110 driver board as general-purpose digital inputs. The library
// leaves them as plain INPUT so sketches that need SPI1 are free to call
// SPI1.begin() and take them over (see header for details).
static constexpr int PIN_SCK  = 27;         // SPI1 SCK1  -> readButton(4)
static constexpr int PIN_MOSI = 26;         // SPI1 MOSI1 -> readButton(5)
static constexpr int PIN_MISO = 1;          // SPI1 MISO1 -> readButton(6)
static constexpr int PIN_CS   = 0;          // SPI1 CS1   -> readButton(7)

// "Emergency" digital inputs on the analog pins. A0/A1 are analog-threshold
// inputs (not as clean for binary reads as the dedicated digital pins),
// and are exposed through readButton(8) and readButton(9) for convenience.
static constexpr int A0_PIN_CONST = A0;     // A0 -> readButton(8)
static constexpr int A1_PIN_CONST = A1;     // A1 -> readButton(9)

// Potentiometer
static constexpr int PIN_POT = A2;          // A2

// Reverse-blink rate for motor activity LEDs (~5 Hz blink = 10 Hz toggle)
static constexpr unsigned long REV_BLINK_PERIOD_MS = 100;

// ----------------------------------------------------------------------------
// Constructor
// ----------------------------------------------------------------------------
me2110::me2110(int /*unused*/)
{
    // Save pins
    _m1EN  = PIN_M1_EN;  _m1IN1 = PIN_M1_IN1;  _m1IN2 = PIN_M1_IN2;
    _m2EN  = PIN_M2_EN;  _m2IN3 = PIN_M2_IN3;  _m2IN4 = PIN_M2_IN4;

    _m1LED = PIN_M1_LED;
    _m2LED = PIN_M2_LED;

    _digi1 = PIN_DIGI1;  _digi2 = PIN_DIGI2;  _digi3 = PIN_DIGI3;  _digi4 = PIN_DIGI4;

    _encA  = PIN_ENC_A;  _encB  = PIN_ENC_B;

    _trackIn   = PIN_TRACK_IN;
    _potPin    = PIN_POT;
    _sckPin    = PIN_SCK;
    _mosiPin   = PIN_MOSI;
    _misoPin   = PIN_MISO;
    _csPin     = PIN_CS;
    _a0Pin     = A0_PIN_CONST;
    _a1Pin     = A1_PIN_CONST;
    _ultraTrig = PIN_US_TRIG;
    _ultraEcho = PIN_US_ECHO;

    // Encoder state
    _encCount = 0; _encDir = 0;
    _aLastState = 0; _bLastState = 0;

    // Blink state
    _m1BlinkOn = false; _m2BlinkOn = false;
    _m1BlinkLastMs = 0; _m2BlinkLastMs = 0;

    // Competition mode off by default
    _compMode = false;

    // Input debounce off by default: readButton() returns raw reads.
    _debounceMs = 0;
    for (int i = 0; i < 10; i++) {
        _btnStableState[i] = 0;
        _btnLastReading[i] = 0;
        _btnLastChange[i]  = 0;
    }

    // LIDAR not initialized yet; init() runs lazily on first readLIDAR() call.
    _lidarInit  = false;
    _lidarReady = false;

    // Modes
    pinMode(_m1EN, OUTPUT);  pinMode(_m1IN1, OUTPUT);  pinMode(_m1IN2, OUTPUT);
    pinMode(_m2EN, OUTPUT);  pinMode(_m2IN3, OUTPUT);  pinMode(_m2IN4, OUTPUT);

    pinMode(_m1LED, OUTPUT); digitalWrite(_m1LED, LOW);
    pinMode(_m2LED, OUTPUT); digitalWrite(_m2LED, LOW);

    pinMode(_digi1, OUTPUT); pinMode(_digi2, OUTPUT); pinMode(_digi3, OUTPUT); pinMode(_digi4, OUTPUT);

    // Encoder: board has external pull-ups, so plain INPUT
    pinMode(_encA, INPUT);  pinMode(_encB, INPUT);

    pinMode(_trackIn, INPUT);

    // SPI pins repurposed as plain digital inputs (readButton 4..7).
    // INPUT_PULLUP keeps the pins at a known HIGH idle state when nothing
    // is driving them, so switches wired between the pin and GND will
    // pull them LOW when pressed (reported as readButton == 1). A sketch
    // that needs hardware SPI1 can still call SPI1.begin() later — that
    // takes over the pins (same as if user code called pinMode() on them)
    // and overrides the pullup, at which point readButton(4..7) is no
    // longer meaningful, exactly like how readButton(2)/(3) are no longer
    // meaningful once the encoder is attached on D2/D3.
    pinMode(_sckPin,  INPUT_PULLUP);
    pinMode(_mosiPin, INPUT_PULLUP);
    pinMode(_misoPin, INPUT_PULLUP);
    pinMode(_csPin,   INPUT_PULLUP);

    // A0/A1 are physical switches (emergency / analog-threshold inputs).
    // Internal pullup so switches wired to GND read as readButton == 1
    // when pressed, matching the convention of the other input pins.
    pinMode(_a0Pin, INPUT_PULLUP);
    pinMode(_a1Pin, INPUT_PULLUP);

    pinMode(_potPin, INPUT);

    pinMode(_ultraTrig, OUTPUT);
    pinMode(_ultraEcho, INPUT);
}

// ----------------------------------------------------------------------------
// ANALOG INPUTS
// ----------------------------------------------------------------------------
int me2110::readPOT() { return analogRead(_potPin); }

// ----------------------------------------------------------------------------
// DIGITAL INPUTS
// ----------------------------------------------------------------------------

int me2110::readButton(int pin)
{
    // Compute the raw reading. Buttons return 1 when the input reads LOW
    // (circuit closed to ground / pressed), matching the myDuino convention.
    //
    //   1 -> D37  track activation circuit
    //   2 -> D2   encoder A
    //   3 -> D3   encoder B
    //   4 -> D27  (SPI1 SCK1  repurposed as digital in)
    //   5 -> D26  (SPI1 MOSI1 repurposed as digital in)
    //   6 -> D1   (SPI1 MISO1 repurposed as digital in)
    //   7 -> D0   (SPI1 CS1   repurposed as digital in)
    //   8 -> A0   emergency / analog-threshold input
    //   9 -> A1   emergency / analog-threshold input
    int reading;
    switch (pin) {
        case 1: reading = !digitalRead(_trackIn); break;
        case 2: reading = !digitalRead(_encA);    break;
        case 3: reading = !digitalRead(_encB);    break;
        case 4: reading = !digitalRead(_sckPin);  break;
        case 5: reading = !digitalRead(_mosiPin); break;
        case 6: reading = !digitalRead(_misoPin); break;
        case 7: reading = !digitalRead(_csPin);   break;
        case 8: reading = !digitalRead(_a0Pin);   break;
        case 9: reading = !digitalRead(_a1Pin);   break;
        default: return 0;
    }

    // No window set: return the raw reading with no debounce filtering.
    if (_debounceMs == 0) return reading;

    // Debounce: accept a new state only after it holds steady for the window.
    if (reading != _btnLastReading[pin]) {
        _btnLastChange[pin]  = millis();
        _btnLastReading[pin] = reading;
    }
    if ((millis() - _btnLastChange[pin]) > _debounceMs) {
        _btnStableState[pin] = reading;
    }
    return _btnStableState[pin];
}

void me2110::debounceInputs(unsigned long ms)
{
    _debounceMs = ms;
}

int me2110::trackCircuit() { return readButton(1); }

// ----------------------------------------------------------------------------
// COMPETITION MODE
// ----------------------------------------------------------------------------
void me2110::competitionMode(bool enabled)
{
    _compMode = enabled;
    // If switching modes leaves outputs in a state that shouldn't be driven,
    // slam them off immediately so we never leave the bench in an unsafe state.
    if (_compMode && !outputsAllowed()) {
        forceAllOutputsOff();
    }
}

bool me2110::competitionMode() { return _compMode; }

bool me2110::outputsAllowed()
{
    // Outputs are always allowed unless comp mode is on AND track is inactive.
    if (!_compMode) return true;
    return readButton(1) == 1;
}

void me2110::forceAllOutputsOff()
{
    // Motors: coast (both INs LOW, EN PWM 0) and clear LED/blink state.
    digitalWrite(_m1IN1, LOW); digitalWrite(_m1IN2, LOW); analogWrite(_m1EN, 0);
    digitalWrite(_m2IN3, LOW); digitalWrite(_m2IN4, LOW); analogWrite(_m2EN, 0);
    digitalWrite(_m1LED, LOW); digitalWrite(_m2LED, LOW);
    _m1BlinkOn = false; _m2BlinkOn = false;

    // MOSFETs off.
    digitalWrite(_digi1, LOW); digitalWrite(_digi2, LOW);
    digitalWrite(_digi3, LOW); digitalWrite(_digi4, LOW);
}

// ----------------------------------------------------------------------------
// DIGITAL OUTPUTS (MOSFETs 1..4)
// ----------------------------------------------------------------------------
void me2110::digital(int pin, int io)
{
    int out = _digi1;
    switch (pin) {
        case 1: out = _digi1; break;
        case 2: out = _digi2; break;
        case 3: out = _digi3; break;
        case 4: out = _digi4; break;
        default: out = _digi1; break;
    }
    // Competition-mode gate: outputs forced LOW when track is inactive.
    if (!outputsAllowed()) {
        digitalWrite(out, LOW);
        return;
    }
    digitalWrite(out, (io == 1) ? HIGH : LOW);
}

// ----------------------------------------------------------------------------
// MOTORS (two DC motors; direction via INx, speed via ENx PWM)
//   dir: 1 = forward, 2 = reverse;  spd: 0..255
//
// Activity LEDs (D23 = motor 1, D22 = motor 2):
//   - stopped (spd == 0):  LED off
//   - forward:             LED solid on
//   - reverse:             LED blinks (~5 Hz) — requires moveMotor() to be
//                          called repeatedly while running in reverse for
//                          the toggle to be visible.
// ----------------------------------------------------------------------------
void me2110::moveMotor(int mot, int dir, int spd)
{
    // Argument sanitization, performed before any pin is touched.
    //
    // A motor number outside 1..2 addresses no hardware, so the call returns
    // with no effect rather than writing to an unrelated pin.
    if (mot != 1 && mot != 2) return;

    // A direction outside 1..2 is ambiguous. Treat it as a stop request so an
    // out-of-range value can never spin a motor in an unintended direction.
    if (dir != 1 && dir != 2) spd = 0;

    spd = clamp255(spd);

    int EN, INa, INb, ledPin;
    bool *blinkOn;
    unsigned long *blinkLast;

    if (mot == 1) {
        EN = _m1EN; INa = _m1IN1; INb = _m1IN2;
        ledPin = _m1LED; blinkOn = &_m1BlinkOn; blinkLast = &_m1BlinkLastMs;
    } else {
        EN = _m2EN; INa = _m2IN3; INb = _m2IN4;
        ledPin = _m2LED; blinkOn = &_m2BlinkOn; blinkLast = &_m2BlinkLastMs;
    }

    // Competition-mode gate: when track is inactive, coast the motor and
    // clear its indicator/blink state regardless of what was requested.
    if (!outputsAllowed()) {
        digitalWrite(INa, LOW); digitalWrite(INb, LOW); analogWrite(EN, 0);
        if (ledPin >= 0) digitalWrite(ledPin, LOW);
        if (blinkOn) *blinkOn = false;
        return;
    }

    if (spd == 0) {
        // Coast: both direction LOW, EN PWM = 0, LED off
        digitalWrite(INa, LOW); digitalWrite(INb, LOW); analogWrite(EN, 0);
        if (ledPin >= 0) digitalWrite(ledPin, LOW);
        if (blinkOn) *blinkOn = false;
        return;
    }

    if (dir == 2) {
        // Reverse: set direction, run motor, blink LED ~5 Hz
        digitalWrite(INa, LOW);  digitalWrite(INb, HIGH);
        analogWrite(EN, spd);
        if (ledPin >= 0) {
            unsigned long now = millis();
            if (now - *blinkLast >= REV_BLINK_PERIOD_MS) {
                *blinkOn = !*blinkOn;
                *blinkLast = now;
            }
            digitalWrite(ledPin, *blinkOn ? HIGH : LOW);
        }
    } else {
        // Forward: set direction, run motor, LED solid on
        digitalWrite(INa, HIGH); digitalWrite(INb, LOW);
        analogWrite(EN, spd);
        if (ledPin >= 0) {
            *blinkOn = false;
            digitalWrite(ledPin, HIGH);
        }
    }
}

// ----------------------------------------------------------------------------
// ENCODER
// Designed to be called from a user-supplied ISR attached to both encoder
// channels (CHANGE on D2 and D3):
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
// ----------------------------------------------------------------------------
void me2110::doEncoder()
{
    _aState = digitalRead(_encA);
    if (_aState != _aLastState) {
        if (digitalRead(_encB) != _aState) { _encCount++; _encDir =  1; }
        else                               { _encCount--; _encDir = -1; }
    }

    _bState = digitalRead(_encB);
    if (_bState != _bLastState) {
        if (digitalRead(_encA) == _bState) { _encCount++; _encDir =  1; }
        else                               { _encCount--; _encDir = -1; }
    }

    _aLastState = _aState;
    _bLastState = _bState;
}

int me2110::encoderCount() { return (int)_encCount; }
int me2110::encoderDir()   { return _encDir; }

// ----------------------------------------------------------------------------
// ULTRASONIC (RCWL-1601)
// A 10 us pulse on TRIG starts a measurement. The sensor then holds ECHO
// high for the round-trip flight time of the burst. Distance follows from
// the speed of sound (0.0343 cm/us), halved for the round trip.
//
// Returns distance in centimeters, or -1 if ECHO never goes high within the
// timeout (no target in range, or the sensor is unpowered/disconnected).
// ----------------------------------------------------------------------------
int me2110::readUltrasonic()
{
    digitalWrite(_ultraTrig, LOW);  delayMicroseconds(2);
    digitalWrite(_ultraTrig, HIGH); delayMicroseconds(10);
    digitalWrite(_ultraTrig, LOW);

    // 30 ms timeout bounds the blocking wait and covers the full rated range.
    unsigned long duration = pulseIn(_ultraEcho, HIGH, 30000UL);
    if (duration == 0) return -1;

    int distance_cm = int((duration * 0.0343f) / 2.0f);
    return distance_cm;
}

// ----------------------------------------------------------------------------
// LIDAR (VL53L0X time-of-flight, I2C)
// Single-shot read returning distance in millimeters. Lazy-initializes the
// sensor on the first call so student sketches don't need to add any
// setup() boilerplate. Returns -1 if the sensor can't be initialized or if
// the read times out.
//
// Wiring: VL53L0X SDA -> Teensy 4.1 A4, SCL -> A5 (default Wire bus),
// VIN -> 3.3V or 5V (carriers vary; check the breakout's regulator), GND.
// ----------------------------------------------------------------------------
int me2110::readLIDAR()
{
    if (!_lidarInit) {
        Wire.begin();
        // 50 ms I2C transaction timeout is plenty for single-shot reads
        // and keeps the sketch responsive if the sensor is missing.
        _vl53l0x.setTimeout(50);
        _lidarReady = _vl53l0x.init();
        _lidarInit  = true;
    }
    if (!_lidarReady) return -1;

    uint16_t mm = _vl53l0x.readRangeSingleMillimeters();
    if (_vl53l0x.timeoutOccurred() || mm == 65535) return -1;
    return (int)mm;
}
