#ifndef ME2110_H
#define ME2110_H
#include "Arduino.h"
#include "me2110_config.h"
#include <type_traits>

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
//     function, it configures the pins the same way as any other Arduino
//     sketch:
//       - Encoder: attachInterrupt() on D2/D3 and call doEncoder(); after
//         that, readButton(2)/(3) returns whatever the encoder lines look
//         like at the moment of the read (i.e. not useful as buttons).
//       - SPI1: call SPI1.begin() and use D26/D1/D27 as MOSI/MISO/SCK
//         (with D0 as CS, or any other pin you prefer for chip-select);
//         after that, readButton(4..7) becomes meaningless for the same
//         reason. Picking one role or the other is the student's call.
//         Note: this is SPI1, not the default SPI (SPI0). Use SPI1.begin()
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
//                   automatically, regardless of the commands in the sketch.
//   - Track closes: every output returns to the state the sketch last
//                   commanded. A contact dropout pauses the outputs and
//                   does not end the run.
//   - The track must hold a new state for 20 ms before the gate changes.
//     This filter is fixed and independent of debounceInputs().
//   - Sketch logic, timers and inputs are never affected. An output left
//     commanded ON turns back on whenever the track closes, including at the
//     start of the next match.
//   - Uses one of the Teensy 4.1's four IntervalTimers (polls D37 at 1 kHz),
//     shared with debounceInputs(). If no timer is free, the gate falls back
//     to updating inside moveMotor(), digital() and trackCircuit() calls.
//
// Input debounce (optional, v1.1.0, timer-sampled since v1.3.0):
//   robot.debounceInputs(ms) filters readButton(). The library samples every
//   switch input once per millisecond in a timer and accepts a new state only
//   after it has held for more than ms milliseconds. Because the sampling runs
//   in the timer, the filter works the same however slow loop() is.
//
//   - A closure that is accepted and then ends between two readButton() calls
//     is still reported once: the next call returns 1, and so does any other
//     read of that input for one more window, so a second read in the same pass
//     of loop() does not miss it. This applies only while the sketch is polling
//     that input (its last read was within 200 ms), so a bump that happened
//     while the sketch was not looking is never reported late.
//   - Reads further apart than the window can still differ. Read each input
//     once at the top of loop() and store it in a variable.
//   - A closure shorter than the window is treated as bounce and ignored.
//     With a window of 15, a closure must last 16 ms or longer to count.
//   - With debounceInputs(0), the default, readButton() returns the pin as it
//     reads at that instant, bounce included.
//   - Uses the same IntervalTimer as competition mode. If no timer is free,
//     the filter runs inside readButton() as it did in v1.2.0.
//
// Range sensors without waiting (v1.3.0):
//   readUltrasonic() and readLIDAR() return the most recent finished
//   measurement and do not hold up loop(). The ultrasonic sensor is pinged
//   about every 60 ms and the LIDAR measures continuously, about every 33 ms,
//   for as long as the sketch keeps calling the read function. The first call,
//   and the first call after a pause of more than 200 ms, waits for a fresh
//   measurement (up to 30 ms ultrasonic, about 35 ms LIDAR), so a sketch that
//   reads a sensor once still gets a current value.
//
//   loop() runs many times between measurements, so most reads repeat the last
//   value. A sketch that averages readings or counts missed echoes must act
//   once per measurement. ultrasonicReady() and lidarReady() return true once
//   for each new one:
//
//     if (robot.ultrasonicReady()) {
//       int d = robot.readUltrasonic();   // a new measurement, or -1 for a miss
//       ...                               // add to the average, count misses
//     }
//
//   - A missed echo or failed measurement (-1) also counts as new, once.
//     Misses arrive about every 60 ms ultrasonic and 33 ms LIDAR while the
//     sensor is unplugged.
//   - The check keeps the sensor measuring by itself, and follows the same
//     200 ms rule as the read functions.
//   - Check each sensor in one place per pass of loop(). A second check in the
//     same pass returns false. Reads do not affect the check.
//
// LIDAR (VL53L0X time-of-flight, I2C):
//   robot.readLIDAR() returns distance in millimeters (single-shot).
//   On the first call the sensor is auto-initialized on the default Wire
//   bus. Returns -1 on init failure or read timeout. Typical range is
//   ~30..1200 mm; effective max depends on target reflectivity / ambient.
// ----------------------------------------------------------------------------

// Telemetry (optional, v1.2.0):
//   robot.telemetry(true) in setup() lets the ME2110 Logic Sandbox show the running robot live
//   over USB: commanded outputs, the competition gate, inputs the sketch has read, and any
//   variables registered with robot.watch(). Nothing is sent until the sandbox asks for it, so a
//   sketch with telemetry on behaves exactly as without it when no sandbox is connected.
//
//     enum DriveState { IDLE, APPROACH, STOPPED };
//     DriveState drive = IDLE;
//     void setup() {
//       robot.telemetry(true);
//       robot.watch("drive", drive);     // up to 16 variables: numbers, bool or enum
//     }
//
//   Telemetry never reads a sensor itself and never waits on USB. Data goes out during library
//   calls (moveMotor, readButton, ...), which every ME2110 sketch makes on each pass of loop().
//   A watched number is reported at most every 20 ms, and its latest value always follows. Enums
//   and bools are reported on every change, so use an enum for a state variable.
//   Close the Arduino IDE Serial Monitor while the sandbox is connected: only one program can
//   hold the port. Serial.print() text still appears in the sandbox console.
//
// SD logging (v1.3.0):
//   With a microSD card in the Teensy 4.1's built-in slot at power-up, the library logs the
//   whole session to RUN_0001.TXT, RUN_0002.TXT, ... on the card: the same frames telemetry
//   sends over USB, so the Logic Sandbox opens the file like a USB recording. No sketch change
//   is needed. robot.telemetry(true) adds the sketch build stamp and robot.watch() adds
//   variables, exactly as for USB.
//
//   - The card is checked once, during the first library call after power-up. Any library
//     call in setup() (robot.competitionMode(true), for example) puts that check in setup().
//   - Card and USB work runs only on library calls from setup() and loop(), never from an interrupt
//     handler or IntervalTimer callback. A sketch that calls the library only from interrupts is
//     not logged.
//   - Card writes never wait on the card. Frames go to a 32 KB RAM buffer, and one 512-byte
//     sector is written per library call, only when the card is idle. If the buffer fills,
//     frames are dropped and counted, and the robot keeps running.
//   - Cutting power is safe. Data reaches the card within about 0.2 s of being logged.
//   - Serial.print() text is not logged. Use robot.watch() for anything the log must show.
//   - robot.sdLogging() returns true while logging, for an indicator LED or a Serial message.
//   - Use a FAT32-formatted card of 32 GB or less, of the type the course specifies. exFAT
//     cards (most 64 GB and larger) are refused with a Serial message.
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
    //   ultrasonicReady(): true once for each new measurement, a miss (-1) included.
    int  readUltrasonic();
    bool ultrasonicReady();

    // TIME-OF-FLIGHT LIDAR (VL53L0X over I2C, default Wire bus)
    // Returns distance in millimeters from a single-shot measurement.
    // On first call the sensor is initialized automatically. Returns -1
    // if initialization fails or the read times out.
    //   lidarReady(): true once for each new measurement, a failed one (-1) included.
    int  readLIDAR();
    bool lidarReady();

    // DIGITAL INPUTS
    int  readButton(int pin);

    // Convenience alias for readButton(1): the track activation circuit.
    // Returns 1 when the track is active (circuit shorted), 0 otherwise.
    int  trackCircuit();

    // INPUT DEBOUNCE (optional)
    // Set the debounce window in milliseconds, 0 to 1000. Pass 0 to disable
    // (default, raw reads). When set, the switches are sampled every
    // millisecond in a timer and readButton() reports a new state only after
    // it has held steady for more than the window. A closure that is accepted
    // and ends between two reads is reported once, starting at the next read
    // and lasting one window.
    void debounceInputs(unsigned long ms);

    // COMPETITION MODE (safety gate)
    // When enabled, outputs are driven only while the track activation
    // circuit is active (20 ms filtered). Track open: motors coast, MOSFETs
    // LOW. Track closed: outputs restore to the last commanded state.
    // Off by default. Call it once in setup(). Calling competitionMode(true)
    // again while it is on has no effect.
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

    // TELEMETRY (optional; see the notes above the class)
    //   telemetry(true): allow streaming to the Logic Sandbox. Off by default.
    //   watch(name, variable): show a global number, bool or enum by name. Call in setup().
    //   The name is the label the sandbox shows; use the variable's own name so the sandbox
    //   can match it to the sketch and show enum states by name.
#if ME2110_TELEMETRY
    // Inline so it compiles inside the sketch: __DATE__ and __TIME__ are the sketch's build time,
    // which the sandbox shows to confirm the latest upload is running.
    inline void telemetry(bool enabled) { _tmEnable(enabled, __DATE__ " " __TIME__); }
    template <typename T> void watch(const char *name, T &variable)
    {
        static_assert(std::is_arithmetic<T>::value || std::is_enum<T>::value,
            "robot.watch() takes a global number, bool or enum variable, not a String, array or struct.");
        static_assert(sizeof(T) <= 8, "robot.watch() takes variables of 8 bytes or less.");
        const char tag = std::is_enum<T>::value ? 'E'
                       : std::is_same<T, bool>::value ? 'b'
                       : std::is_floating_point<T>::value ? 'f'
                       : std::is_signed<T>::value ? 'i' : 'u';
        _tmWatch(name, (const volatile void *)&variable, (uint8_t)sizeof(T), tag);
    }
#else
    inline void telemetry(bool) {}
    template <typename T> void watch(const char *, T &) {}
#endif

    // SD LOGGING (optional; see the notes above the class)
    //   true while this session is being logged to the card in the built-in slot.
    bool sdLogging();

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
    volatile unsigned long _debounceMs;
    int           _btnStableState[10];
    int           _btnLastReading[10];
    unsigned long _btnLastChange[10];
    unsigned long _btnLastCall[10];   // last readButton() call per input
    bool          _btnEverRead[10];   // false until the first read
    bool          _btnHold[10];       // reporting a closure that ended between two reads
    unsigned long _btnHoldFrom[10];   // when that report began

    // Timer-sampled switch inputs, indexed 1..9. Written by the 1 kHz tick while a debounce
    // window is set, read by readButton() with interrupts off.
    volatile uint8_t  _inStable[10];   // filtered state: 1 = closed
    volatile uint16_t _inCount[10];    // samples in a row that differ from the filtered state
    volatile bool     _inLatch[10];    // a closure was accepted since the last read
    int  rawButton(int pin);
    void sampleInputs();
    void startTick();
    void tick();

    // Ultrasonic pins
    int _ultraTrig;
    int _ultraEcho;
    // Ultrasonic, measured by a pin interrupt on ECHO
    volatile uint32_t _usRiseUs = 0, _usWidthUs = 0;
    volatile bool _usHigh = false, _usNew = false;
    bool _usAttached = false, _usEver = false, _usPending = false;
    unsigned long _usTrigMs = 0, _usLastCall = 0, _usDoneMs = 0;
    int _usLast = -1;
    bool _usFresh = false;            // a measurement ultrasonicReady() has not reported yet
    void echoEdge();
    void usPing();
    void usCollect();
    void usMiss();
    void usService();
    friend void me2110_echoISR();

    // LIDAR (VL53L0X) lazy-init state. Sensor instance lives in me2110.cpp
    // to keep the VL53L0X library out of this header.
    bool _lidarInit;
    bool _lidarReady;
    bool _lidarEver = false;
    unsigned long _lidarLastCall = 0, _lidarInitMs = 0, _lidarPollMs = 0, _lidarGoodMs = 0;
    int _lidarLast = -1;
    bool _lidarFresh = false;         // a measurement lidarReady() has not reported yet
    unsigned long _lidarFreshMs = 0;
    void lidarStore(unsigned int mm);
    void lidarService();

    // Competition mode state. _gateOpen == true means outputs pass through.
    // Shared with the IntervalTimer ISR, so volatile.
    volatile bool _compMode;
    volatile bool _gateOpen;
    volatile bool _gateCandidate;          // last raw track reading seen
    volatile unsigned long _gateCandidateSince;
    bool _gateTimerRunning;                // the 1 kHz tick (gate and switch sampling) is running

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
    int _readButtonImpl(int pin);

    // ---- telemetry state (me2110_telemetry.cpp)
    // _tmService() runs at the end of every library call. With telemetry off and no card it is
    // one test.
#if ME2110_TELEMETRY
    inline void _tmService() { if (_tmOn || _sdState) _tmServiceSlow(); }
#else
    inline void _tmService() {}
#endif
    void _tmEnable(bool on, const char *build);
    void _tmWatch(const char *name, const volatile void *addr, uint8_t size, char tag);
    void _tmServiceSlow();
    void _tmServiceRun(unsigned long now);
    void _tmListen();
    void _tmCommand();
    void _tmHello();
    int  _tmFormatHello(char *f);
    int  _tmFormatSnapshot(char *f, unsigned long now, unsigned long dropped);
    void _tmFlushEvents();
    void _tmPushISR(uint8_t kind, uint8_t idx, double a, double b, unsigned long t);
    bool _tmSend(const char *buf, int len);
    double _tmRead(uint8_t i) const;

    static const uint8_t TM_WATCHES = 16;
    static const uint8_t TM_RING = 64;
    struct TmWatch { const char *name; const volatile void *addr; uint8_t size; char tag; double last; unsigned long evMs; };
    struct TmEvent { unsigned long t; uint8_t kind; uint8_t idx; double a; double b; };

    volatile bool _tmBusy = false;    // the service is running: a library call made meanwhile skips it
    bool _tmOn = false;               // telemetry(true) was called
    bool _tmStreaming = false;        // the sandbox sent a start command and is still connected
    const char *_tmBuild = "";
    unsigned long _tmPeriod = 50;     // snapshot period, ms
    unsigned long _tmLastSnap = 0, _tmLastListen = 0, _tmLastCall = 0, _tmGap = 0;
    unsigned long _tmDropped = 0;
    TmWatch _tmW[TM_WATCHES];
    uint8_t _tmWN = 0;
    volatile TmEvent _tmRingBuf[TM_RING];
    volatile uint8_t _tmHead = 0, _tmTail = 0;
    char _tmCmd[24];
    uint8_t _tmCmdLen = 0;
    bool _tmInCmd = false;
    // last values the sketch read, and when (-32768 = never read)
    int16_t _tmBtn[10];
    int _tmUs = -32768, _tmLidar = -32768, _tmPot = -32768;
    unsigned long _tmUsT = 0, _tmLidarT = 0;
    // last commanded outputs sent, to detect changes
    int _tmSentDir[3], _tmSentSpd[3], _tmSentDigi[5];

    // ---- SD logging state (me2110_sdlog.cpp). File and buffer objects live in that file.
    void _sdProbe();
    void _sdService(unsigned long now);
    bool _sdPut(const char *buf, int len);
    uint8_t _sdState = 0;             // 0 off or no card, 1 card not checked yet, 2 logging
    bool _sdHelloDue = false;         // watch list or build stamp changed: write a new hello
    unsigned long _sdLastSnap = 0;
    unsigned long _sdDropped = 0;     // frames or events lost since the last snapshot on the card
};

#endif // ME2110_H
