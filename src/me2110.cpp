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

// Competition-mode gate: track must hold a new state this long before the
// gate changes, and the track pin is polled at this period.
static constexpr unsigned long GATE_FILTER_MS   = 20;
static constexpr unsigned long GATE_POLL_US     = 1000;

// ME2110_FAST_INPUTS (me2110_config.h): timer-sampled switches and range
// sensor reads that do not wait. 0 restores the v1.2.0 behavior.
static constexpr bool FAST_INPUTS = ME2110_FAST_INPUTS;

// A closure caught between two reads is reported only while the sketch is
// polling that input: its previous read was no longer ago than this.
static constexpr unsigned long INPUT_POLL_MS    = 200;
// A range sensor read waits for a fresh measurement when the previous read
// was longer ago than this (the sketch is not reading it continuously).
static constexpr unsigned long SENSOR_POLL_MS   = 200;
// Ultrasonic: time between pings, and the longest echo that counts (30 ms,
// about 5 m, the same limit the blocking read used).
static constexpr unsigned long US_CYCLE_MS      = 60;
static constexpr uint32_t      US_MAX_ECHO_US   = 30000;
// LIDAR: how often the sensor is asked whether a measurement is ready, how
// long without one before the sensor counts as lost, and how often a lost
// sensor is started again.
static constexpr unsigned long LIDAR_POLL_MS    = 5;
static constexpr unsigned long LIDAR_CYCLE_MS   = 33;     // one miss counted this often while the sensor is not answering
static constexpr unsigned long LIDAR_LOST_MS    = 200;
static constexpr unsigned long LIDAR_RETRY_MS   = 1000;

// The 1 kHz tick and the instance it services. The library supports a single
// me2110 object per sketch, which is how every ME2110 sketch is written.
// The tick runs the competition gate and, while a debounce window is set,
// samples the switch inputs.
static IntervalTimer _gateTimer;
static me2110 *_gateInstance = nullptr;

void me2110_gateISR()
{
    if (_gateInstance) _gateInstance->tick();
}

void me2110_echoISR()
{
    if (_gateInstance) _gateInstance->echoEdge();
}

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

    // Competition mode off by default: gate open, outputs pass through.
    _compMode = false;
    _gateOpen = true;
    _gateCandidate = false;
    _gateCandidateSince = 0;
    _gateTimerRunning = false;

    // Nothing commanded yet: all outputs off.
    for (int i = 0; i < 5; i++) _reqDigi[i] = 0;
    for (int i = 0; i < 3; i++) { _reqMotDir[i] = 1; _reqMotSpd[i] = 0; }

    // Input debounce off by default: readButton() returns raw reads.
    _debounceMs = 0;
    for (int i = 0; i < 10; i++) {
        _btnStableState[i] = 0;
        _btnLastReading[i] = 0;
        _btnLastChange[i]  = 0;
        _btnLastCall[i]    = 0;
        _btnEverRead[i]    = false;
        _btnHold[i]        = false;
        _btnHoldFrom[i]    = 0;
        _inStable[i] = 0; _inCount[i] = 0; _inLatch[i] = false;
    }

#if ME2110_TELEMETRY
    for (int i = 0; i < 10; i++) _tmBtn[i] = -32768;
    for (int i = 0; i < 3; i++) { _tmSentDir[i] = 1; _tmSentSpd[i] = 0; }
    for (int i = 0; i < 5; i++) _tmSentDigi[i] = 0;
#endif
#if ME2110_SDLOG
    _sdState = 1;   // look for a card during the first library call (me2110_sdlog.cpp)
#endif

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
int me2110::readPOT()
{
    int v = analogRead(_potPin);
#if ME2110_TELEMETRY
    _tmPot = v;
#endif
    _tmService();
    return v;
}

// ----------------------------------------------------------------------------
// DIGITAL INPUTS
// ----------------------------------------------------------------------------

int me2110::readButton(int pin)
{
    int v = _readButtonImpl(pin);
#if ME2110_TELEMETRY
    if (pin >= 1 && pin <= 9) _tmBtn[pin] = (int16_t)v;
#endif
    _tmService();
    return v;
}

int me2110::_readButtonImpl(int pin)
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
    if (pin < 1 || pin > 9) return 0;

    // No window set: return the raw reading with no debounce filtering.
    if (_debounceMs == 0) return rawButton(pin);

    unsigned long now = millis();

    // Timer-sampled filter (v1.3.0). The tick keeps the filtered state current,
    // so there is nothing to resync however long ago this input was last read.
    if (FAST_INPUTS && _gateTimerRunning) {
        noInterrupts();
        const int  stable  = _inStable[pin];
        const bool latched = _inLatch[pin];
        _inLatch[pin] = false;
        interrupts();
        // A closure that came and went since the last read counts once, but only
        // while the sketch is polling this input. Otherwise a bump from before
        // the sketch started looking would be reported late.
        const bool polling = _btnEverRead[pin] && (now - _btnLastCall[pin]) <= INPUT_POLL_MS;
        _btnLastCall[pin] = now;
        _btnEverRead[pin] = true;
        // Keep reporting it for one debounce window, so a second read of this input in
        // the same pass of loop() does not miss it.
        if (latched && polling && !stable) {
            _btnHold[pin]     = true;
            _btnHoldFrom[pin] = now;
        } else if (_btnHold[pin] && (now - _btnHoldFrom[pin]) >= _debounceMs) {
            _btnHold[pin] = false;
        }
        return (stable || _btnHold[pin]) ? 1 : 0;
    }

    // No timer available (or ME2110_FAST_INPUTS 0): filter inside this call.
    const int reading = rawButton(pin);

    // Resync: if this input was never read, or has not been read for longer
    // than the debounce window, its stored state is stale (it may be from an
    // earlier state of the sketch or an earlier match). Accept the current
    // raw reading instead of returning the old value.
    if (!_btnEverRead[pin] || (now - _btnLastCall[pin]) > _debounceMs) {
        _btnStableState[pin] = reading;
        _btnLastReading[pin] = reading;
        _btnLastChange[pin]  = now;
        _btnEverRead[pin]    = true;
    }
    _btnLastCall[pin] = now;

    // Debounce: accept a new state only after it holds steady for the window.
    if (reading != _btnLastReading[pin]) {
        _btnLastChange[pin]  = now;
        _btnLastReading[pin] = reading;
    }
    if ((now - _btnLastChange[pin]) > _debounceMs) {
        _btnStableState[pin] = reading;
    }
    return _btnStableState[pin];
}

// One switch input as the pin reads right now: 1 = closed (pin LOW).
int me2110::rawButton(int pin)
{
    switch (pin) {
        case 1: return !digitalRead(_trackIn);
        case 2: return !digitalRead(_encA);
        case 3: return !digitalRead(_encB);
        case 4: return !digitalRead(_sckPin);
        case 5: return !digitalRead(_mosiPin);
        case 6: return !digitalRead(_misoPin);
        case 7: return !digitalRead(_csPin);
        case 8: return !digitalRead(_a0Pin);
        case 9: return !digitalRead(_a1Pin);
        default: return 0;
    }
}

// Runs in the 1 kHz tick while a debounce window is set. A new state is
// accepted once it has been sampled more than _debounceMs times in a row,
// which is "held for more than the window" at one sample per millisecond.
void me2110::sampleInputs()
{
    const unsigned long need = _debounceMs;
    for (int pin = 1; pin <= 9; pin++) {
        const uint8_t raw = (uint8_t)rawButton(pin);
        if (raw == _inStable[pin]) { _inCount[pin] = 0; continue; }
        if (++_inCount[pin] > need) {
            _inStable[pin] = raw;
            _inCount[pin]  = 0;
            if (raw) _inLatch[pin] = true;   // a closure: remember it until the next read
        }
    }
}

void me2110::tick()
{
    updateGate();                         // returns at once when competition mode is off
    if (_debounceMs != 0) sampleInputs();
}

// Start the shared 1 kHz tick if it is not running. If all four IntervalTimers
// are taken, the gate and the debounce filter fall back to running inside
// library calls.
void me2110::startTick()
{
    if (_gateTimerRunning) return;
    _gateInstance = this;
    _gateTimerRunning = _gateTimer.begin(me2110_gateISR, GATE_POLL_US);
}

void me2110::debounceInputs(unsigned long ms)
{
    if (ms > 1000) ms = 1000;
    noInterrupts();
    _debounceMs = ms;
    // Start the filter from what the switches read now, with no closure pending.
    for (int pin = 1; pin <= 9; pin++) {
        _inStable[pin] = (uint8_t)rawButton(pin);
        _inCount[pin]  = 0;
        _inLatch[pin]  = false;
        _btnHold[pin]  = false;
    }
    interrupts();
    if (FAST_INPUTS && ms != 0) startTick();
    _tmService();
}

int me2110::trackCircuit()
{
    // Fallback gate service if no IntervalTimer was available.
    if (_compMode && !_gateTimerRunning) {
        noInterrupts(); updateGate(); interrupts();
    }
    return readButton(1);   // readButton() runs the telemetry service
}

// ----------------------------------------------------------------------------
// COMPETITION MODE
// ----------------------------------------------------------------------------
void me2110::competitionMode(bool enabled)
{
    if (enabled) {
        // Already on: leave the gate alone. Without this, a sketch that calls
        // competitionMode(true) on every pass of loop() would restart the 20 ms
        // filter each time, the gate would never open, and no output would ever run.
        if (_compMode) { _tmService(); return; }
        noInterrupts();
        _compMode = true;
        // Start blocked. The gate opens once the track has read active for
        // the full filter window, so outputs never twitch at power-up.
        _gateOpen = false;
        _gateCandidate = false;
        _gateCandidateSince = millis();
        applyAllOutputs();
        interrupts();

        // If all four IntervalTimers are taken, the gate is serviced
        // from moveMotor(), digital() and trackCircuit() instead.
        startTick();
    } else {
        // The tick keeps running if the debounce filter still needs it.
        if (_gateTimerRunning && !(FAST_INPUTS && _debounceMs != 0)) {
            _gateTimer.end();
            _gateTimerRunning = false;
        }
        noInterrupts();
        _compMode = false;
        _gateOpen = true;
        applyAllOutputs();   // restore whatever the sketch has commanded
        interrupts();
    }
    _tmService();
}

bool me2110::competitionMode() { return _compMode; }

// ----------------------------------------------------------------------------
// COMPETITION-MODE GATE
// Runs at 1 kHz from the IntervalTimer ISR. Reads the track pin directly
// (independent of debounceInputs) and changes the gate only after the new
// state has held for GATE_FILTER_MS. On a change, every output is re-driven
// from its commanded state, so outputs restore after a dropout.
// Callers outside the ISR must hold noInterrupts().
// ----------------------------------------------------------------------------
void me2110::updateGate()
{
    if (!_compMode) return;

    bool active = (digitalRead(_trackIn) == LOW);   // shorted = active
    unsigned long now = millis();

    if (active != _gateCandidate) {
        _gateCandidate = active;
        _gateCandidateSince = now;
    }
    if (_gateCandidate != _gateOpen &&
        (now - _gateCandidateSince) >= GATE_FILTER_MS) {
        _gateOpen = _gateCandidate;
        applyAllOutputs();
#if ME2110_TELEMETRY
        if (_tmStreaming || _sdState == 2) _tmPushISR('G', 0, _gateOpen ? 1 : 0, 0, now);   // interrupts are off here
#endif
    }
}

void me2110::applyDigital(int pin)
{
    int out;
    switch (pin) {
        case 1: out = _digi1; break;
        case 2: out = _digi2; break;
        case 3: out = _digi3; break;
        case 4: out = _digi4; break;
        default: return;
    }
    bool on = _gateOpen && (_reqDigi[pin] == 1);
    digitalWrite(out, on ? HIGH : LOW);
}

void me2110::applyMotor(int mot)
{
    int EN, INa, INb, ledPin;
    volatile bool *blinkOn;
    if (mot == 1) {
        EN = _m1EN; INa = _m1IN1; INb = _m1IN2; ledPin = _m1LED; blinkOn = &_m1BlinkOn;
    } else if (mot == 2) {
        EN = _m2EN; INa = _m2IN3; INb = _m2IN4; ledPin = _m2LED; blinkOn = &_m2BlinkOn;
    } else {
        return;
    }

    int dir = _reqMotDir[mot];
    int spd = _reqMotSpd[mot];

    if (!_gateOpen || spd == 0) {
        // Coast: both direction LOW, EN PWM = 0, LED off
        digitalWrite(INa, LOW); digitalWrite(INb, LOW); analogWrite(EN, 0);
        digitalWrite(ledPin, LOW);
        *blinkOn = false;
        return;
    }

    if (dir == 2) {
        digitalWrite(INa, LOW);  digitalWrite(INb, HIGH);
        analogWrite(EN, spd);
        digitalWrite(ledPin, *blinkOn ? HIGH : LOW);
    } else {
        digitalWrite(INa, HIGH); digitalWrite(INb, LOW);
        analogWrite(EN, spd);
        digitalWrite(ledPin, HIGH);
    }
}

void me2110::applyAllOutputs()
{
    // A restored reverse motor shows its LED on until the sketch's next
    // moveMotor() call resumes the blink.
    if (_gateOpen) {
        if (_reqMotDir[1] == 2 && _reqMotSpd[1] > 0) _m1BlinkOn = true;
        if (_reqMotDir[2] == 2 && _reqMotSpd[2] > 0) _m2BlinkOn = true;
    }
    applyMotor(1);
    applyMotor(2);
    for (int p = 1; p <= 4; p++) applyDigital(p);
}

// ----------------------------------------------------------------------------
// DIGITAL OUTPUTS (MOSFETs 1..4)
// Records the command, then drives the pin through the competition gate.
// pin outside 1..4: no effect (v1.0 silently wrote MOSFET 1).
// ----------------------------------------------------------------------------
void me2110::digital(int pin, int io)
{
    if (pin < 1 || pin > 4) return;

    noInterrupts();
    if (_compMode && !_gateTimerRunning) updateGate();
    _reqDigi[pin] = (io == 1) ? 1 : 0;
    applyDigital(pin);
    interrupts();
    _tmService();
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
    if (dir != 2) dir = 1;   // stop requests already carry spd == 0

    volatile bool *blinkOn  = (mot == 1) ? &_m1BlinkOn     : &_m2BlinkOn;
    unsigned long *blinkLast = (mot == 1) ? &_m1BlinkLastMs : &_m2BlinkLastMs;

    noInterrupts();
    if (_compMode && !_gateTimerRunning) updateGate();

    // Record the command. The gate decides whether it is actually driven.
    _reqMotDir[mot] = dir;
    _reqMotSpd[mot] = spd;

    // Reverse-blink bookkeeping (~5 Hz). Forward or stopped clears it.
    if (dir == 2 && spd > 0) {
        unsigned long now = millis();
        if (now - *blinkLast >= REV_BLINK_PERIOD_MS) {
            *blinkOn = !*blinkOn;
            *blinkLast = now;
        }
    } else {
        *blinkOn = false;
    }

    applyMotor(mot);
    interrupts();
    _tmService();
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

int me2110::encoderCount() { _tmService(); return (int)_encCount; }
int me2110::encoderDir()   { _tmService(); return _encDir; }

// ----------------------------------------------------------------------------
// ULTRASONIC (RCWL-1601)
// A 10 us pulse on TRIG starts a measurement. The sensor then holds ECHO
// high for the round-trip flight time of the burst. Distance follows from
// the speed of sound (0.0343 cm/us), halved for the round trip.
//
// Returns distance in centimeters, or -1 if no echo came back within 30 ms
// (no target in range, or the sensor is unpowered/disconnected).
//
// v1.3.0: the echo is timed by a pin interrupt, so this call does not wait.
// While the sketch keeps calling it, the sensor is pinged about every 60 ms
// and the call returns the latest finished measurement. The first call, and
// the first call after a pause of more than 200 ms, pings and waits for the
// echo (up to 30 ms), so a sketch that reads the sensor once gets a current
// value. ECHO has a pull-down, so an unplugged sensor reads -1 instead of noise.
//
// ultrasonicReady() runs the same step and returns true once for each finished
// measurement, a missed echo (-1) included. It keeps the sensor going by itself.
// ----------------------------------------------------------------------------

// Pin interrupt on ECHO (both edges): time the high pulse.
void me2110::echoEdge()
{
    const uint32_t t = micros();
    if (digitalRead(_ultraEcho)) { _usRiseUs = t; _usHigh = true; }
    else if (_usHigh)            { _usWidthUs = t - _usRiseUs; _usHigh = false; _usNew = true; }
}

// Send one ping. Any echo still in flight from the previous ping is dropped.
void me2110::usPing()
{
    noInterrupts(); _usNew = false; _usHigh = false; interrupts();
    digitalWrite(_ultraTrig, LOW);  delayMicroseconds(2);
    digitalWrite(_ultraTrig, HIGH); delayMicroseconds(10);
    digitalWrite(_ultraTrig, LOW);
    _usTrigMs  = millis();
    _usPending = true;
}

// Take a finished echo, if the interrupt has one.
void me2110::usCollect()
{
    noInterrupts();
    const bool got = _usNew; const uint32_t width = _usWidthUs; _usNew = false;
    interrupts();
    if (!got || !_usPending) return;   // not waiting for one: this ping was already counted as a miss
    _usPending = false;
    _usLast    = (width > US_MAX_ECHO_US) ? -1 : int((width * 0.0343f) / 2.0f);
    _usDoneMs  = millis();
    _usFresh   = true;
}

void me2110::usMiss()
{
    _usPending = false; _usLast = -1; _usDoneMs = millis(); _usFresh = true;
}

// One step of the ultrasonic sensor, shared by readUltrasonic() and ultrasonicReady().
void me2110::usService()
{
    if (!FAST_INPUTS) {
        // v1.2.0 behavior: ping and wait for the echo.
        digitalWrite(_ultraTrig, LOW);  delayMicroseconds(2);
        digitalWrite(_ultraTrig, HIGH); delayMicroseconds(10);
        digitalWrite(_ultraTrig, LOW);
        unsigned long duration = pulseIn(_ultraEcho, HIGH, 30000UL);
        _usLast = duration == 0 ? -1 : int((duration * 0.0343f) / 2.0f);
        _usDoneMs = millis();
    } else {
        if (!_usAttached) {
            pinMode(_ultraEcho, INPUT_PULLDOWN);
            _gateInstance = this;
            attachInterrupt(digitalPinToInterrupt(_ultraEcho), me2110_echoISR, CHANGE);
            _usAttached = true;
        }
        const unsigned long now = millis();
        const bool polling = _usEver && (now - _usLastCall) <= SENSOR_POLL_MS;
        _usLastCall = now;
        _usEver = true;
        if (!polling) {
            // First read, or first after a pause: measure now and wait for it.
            usPing();
            const uint32_t t0 = micros();
            while (!_usNew && (micros() - t0) < US_MAX_ECHO_US + 2000UL) { }
            if (_usNew) usCollect();
            else usMiss();                          // no echo; a late one is dropped
        } else {
            usCollect();
            if (now - _usTrigMs >= US_CYCLE_MS) {
                if (_usPending) usMiss();           // the last ping never came back
                usPing();
            }
        }
    }
#if ME2110_TELEMETRY
    _tmUs = _usLast; _tmUsT = _usDoneMs;
#endif
    _tmService();
}

int me2110::readUltrasonic() { usService(); return _usLast; }

bool me2110::ultrasonicReady()
{
    if (!FAST_INPUTS) return true;   // every readUltrasonic() call makes its own measurement
    usService();
    const bool fresh = _usFresh;
    _usFresh = false;
    return fresh;
}

// ----------------------------------------------------------------------------
// LIDAR (VL53L0X time-of-flight, I2C)
// Returns distance in millimeters. Lazy-initializes the sensor on the first
// call so student sketches don't need to add any setup() boilerplate.
// Returns -1 if the sensor can't be initialized or stops answering.
//
// v1.3.0: the sensor measures continuously (about every 33 ms) and this call
// returns the latest finished measurement without waiting. It asks the sensor
// whether a new one is ready at most every 5 ms, which costs one short I2C
// read. The first call, and the first call after a pause of more than 200 ms,
// waits for a fresh measurement, so a sketch that reads the sensor once gets
// a current value. A sensor that fails to start, or stops answering for
// 200 ms, reads -1 and is started again once per second.
//
// lidarReady() runs the same step and returns true once for each finished
// measurement. While the sensor is not answering, each 33 ms without one counts
// as a failed measurement (-1), so a sketch can count misses the same way as
// with the ultrasonic sensor.
//
// Wiring: VL53L0X SDA -> Teensy 4.1 A4, SCL -> A5 (default Wire bus),
// VIN -> 3.3V or 5V (carriers vary; check the breakout's regulator), GND.
// ----------------------------------------------------------------------------
void me2110::lidarStore(unsigned int mm)
{
    _lidarFresh = true; _lidarFreshMs = millis();
    if (_vl53l0x.timeoutOccurred() || _vl53l0x.last_status != 0 || mm == 65535) {
        // The sensor did not answer: report -1 and start it again later.
        _lidarLast = -1; _lidarReady = false; _lidarInitMs = millis();
        return;
    }
    _lidarLast   = (int)mm;
    _lidarGoodMs = millis();
}

// One step of the LIDAR, shared by readLIDAR() and lidarReady().
void me2110::lidarService()
{
    if (!FAST_INPUTS) {
        // v1.2.0 behavior: one single-shot measurement per call.
        if (!_lidarInit) {
            Wire.begin();
            _vl53l0x.setTimeout(50);
            _lidarReady = _vl53l0x.init();
            _lidarInit  = true;
        }
        _lidarLast = -1;
        if (_lidarReady) {
            uint16_t mm = _vl53l0x.readRangeSingleMillimeters();
            if (!_vl53l0x.timeoutOccurred() && mm != 65535) _lidarLast = (int)mm;
        }
        _lidarGoodMs = millis();
    } else {
        const unsigned long now = millis();
        bool polling = _lidarEver && (now - _lidarLastCall) <= SENSOR_POLL_MS;
        _lidarLastCall = now;
        _lidarEver = true;

        if (!_lidarReady && (!_lidarInit || (now - _lidarInitMs) >= LIDAR_RETRY_MS)) {
            if (!_lidarInit) Wire.begin();
            // 50 ms I2C timeout keeps the sketch responsive if the sensor is missing.
            _vl53l0x.setTimeout(50);
            _lidarReady  = _vl53l0x.init();
            _lidarInit   = true;
            _lidarInitMs = millis();
            _lidarLast   = -1;
            if (_lidarReady) { _vl53l0x.startContinuous(); _lidarGoodMs = millis(); polling = false; }
        }
        if (_lidarReady) {
            if (!polling) {
                // First read, or first after a pause: drop a measurement that has been
                // waiting in the sensor, then wait for a fresh one (about 33 ms).
                if (_vl53l0x.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) (void)_vl53l0x.readRangeContinuousMillimeters();
                lidarStore(_vl53l0x.readRangeContinuousMillimeters());
                _lidarPollMs = millis();
            } else if (now - _lidarPollMs >= LIDAR_POLL_MS) {
                _lidarPollMs = now;
                const uint8_t ready = _vl53l0x.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07;
                if (_vl53l0x.last_status != 0) lidarStore(65535);                       // no answer on the bus
                else if (ready) lidarStore(_vl53l0x.readRangeContinuousMillimeters());
                else if (now - _lidarGoodMs > LIDAR_LOST_MS) lidarStore(65535);        // stopped measuring
            }
        } else if (!polling || now - _lidarFreshMs >= LIDAR_CYCLE_MS) {
            _lidarFresh = true; _lidarFreshMs = now;                                   // no sensor: one more miss
        }
    }
#if ME2110_TELEMETRY
    _tmLidar = _lidarLast; _tmLidarT = (_lidarLast < 0) ? millis() : _lidarGoodMs;   // when this value was measured
#endif
    _tmService();
}

int me2110::readLIDAR() { lidarService(); return _lidarLast; }

bool me2110::lidarReady()
{
    if (!FAST_INPUTS) return true;   // every readLIDAR() call makes its own measurement
    lidarService();
    const bool fresh = _lidarFresh;
    _lidarFresh = false;
    return fresh;
}
