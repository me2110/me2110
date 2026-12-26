// me2110 telemetry: streams the robot's state to the ME2110 Logic Sandbox over USB serial.
//
// Wire protocol version 1. ASCII, one frame per line, every frame starting with the Record
// Separator byte 0x1E so the sandbox can tell frames apart from the sketch's Serial.print text.
//
//   Sandbox to Teensy:  RS?S <ms>   start streaming, snapshot period in ms (20..1000)
//                       RS?X        stop streaming
//                       RS?H        send hello
//   Teensy to sandbox:  RSH ...     hello: protocol, library version, sketch build stamp, watches
//                       RSS ...     snapshot of every signal
//                       RSE ...     event: a watched variable, commanded output or the gate changed
//
// Rules this file keeps:
//   - Nothing is sent until the sandbox sends a start command.
//   - Never waits on USB: a frame that does not fit in the transmit buffer is dropped and counted.
//   - Never reads a sensor: snapshots report the values the sketch last read.
//   - Only the gate ISR touches the event ring from interrupt context, and it only stores an event.
//   - The same frames go to the SD card when one is logging (me2110_sdlog.cpp). Lines starting
//     with RS# exist only on the card and carry logger diagnostics the sandbox does not plot.
#include "Arduino.h"
#include "me2110.h"

#if ME2110_TELEMETRY

#include <stdio.h>
#include <string.h>

static constexpr char RS = 0x1E;
static constexpr unsigned long LISTEN_MS = 20;      // check for sandbox commands at most this often
static constexpr unsigned long NUM_WATCH_MS = 20;   // a watched number sends events at most this often
static constexpr int FRAME_MAX = 512;               // one frame, formatted before a single write

void me2110::_tmEnable(bool on, const char *build)
{
    _tmOn = on;
    _tmBuild = build;
    if (_sdState == 2) _sdHelloDue = true;   // the card's hello should carry the build stamp
    if (!on) _tmStreaming = false;
    _tmLastCall = millis();
}

void me2110::_tmWatch(const char *name, const volatile void *addr, uint8_t size, char tag)
{
    if (_sdState == 2) _sdHelloDue = true;   // the card's hello should list this watch
    // Registering the same name again updates it instead of adding a second entry.
    for (uint8_t i = 0; i < _tmWN; i++) {
        if (strcmp(_tmW[i].name, name) == 0) { _tmW[i].addr = addr; _tmW[i].size = size; _tmW[i].tag = tag; return; }
    }
    if (_tmWN >= TM_WATCHES) return;
    TmWatch &w = _tmW[_tmWN];
    w.name = name; w.addr = addr; w.size = size; w.tag = tag; w.last = 0; w.evMs = millis() - NUM_WATCH_MS;
    _tmWN++;
    w.last = _tmRead(_tmWN - 1);
}

// Current value of watch i, widened to double. Reads 1, 2, 4 or 8 bytes as the type requires.
double me2110::_tmRead(uint8_t i) const
{
    const TmWatch &w = _tmW[i];
    const volatile void *p = w.addr;
    if (w.tag == 'f') return w.size == 4 ? (double)*(const volatile float *)p : *(const volatile double *)p;
    if (w.tag == 'b') return *(const volatile bool *)p ? 1 : 0;
    const bool sgn = (w.tag == 'i' || w.tag == 'E');
    switch (w.size) {
        case 1: return sgn ? (double)*(const volatile int8_t *)p  : (double)*(const volatile uint8_t *)p;
        case 2: return sgn ? (double)*(const volatile int16_t *)p : (double)*(const volatile uint16_t *)p;
        case 4: return sgn ? (double)*(const volatile int32_t *)p : (double)*(const volatile uint32_t *)p;
        default: return sgn ? (double)*(const volatile int64_t *)p : (double)*(const volatile uint64_t *)p;
    }
}

// Append a number: integers without decimals, floats with up to 3 decimals.
static int putNum(char *b, int n, double v, char tag)
{
    if (tag != 'f') return snprintf(b, n, "%lld", (long long)v);
    const bool neg = v < 0; if (neg) v = -v;
    long long whole = (long long)v;
    int milli = (int)((v - (double)whole) * 1000.0 + 0.5);
    if (milli >= 1000) { whole++; milli -= 1000; }
    return snprintf(b, n, "%s%lld.%03d", neg ? "-" : "", whole, milli);
}

// Names travel inside a comma and colon separated list, so those characters and spaces become '_'.
static int putName(char *b, int n, const char *s)
{
    int k = 0;
    for (; s[k] && k < n - 1 && k < 24; k++) { char c = s[k]; b[k] = (c == ' ' || c == ',' || c == ':' || c == '=') ? '_' : c; }
    b[k] = 0;
    return k;
}

bool me2110::_tmSend(const char *buf, int len)
{
    if (Serial.availableForWrite() < len) { _tmDropped++; return false; }
    Serial.write((const uint8_t *)buf, len);
    return true;
}

// f must hold FRAME_MAX bytes. Returns the frame length, newline included.
int me2110::_tmFormatHello(char *f)
{
    int n = 0;
    n += snprintf(f + n, FRAME_MAX - n, "%cH 1 me2110=" ME2110_VERSION " built=%s w=", RS, _tmBuild);
    for (uint8_t i = 0; i < _tmWN && n < FRAME_MAX - 40; i++) {
        if (i) f[n++] = ',';
        n += putName(f + n, FRAME_MAX - n, _tmW[i].name);
        n += snprintf(f + n, FRAME_MAX - n, ":%c", _tmW[i].tag);
    }
    f[n++] = '\n';
    return n;
}

void me2110::_tmHello()
{
    char f[FRAME_MAX];
    const int n = _tmFormatHello(f);
    _tmSend(f, n);
}

// Called from the gate ISR, or from code that already holds noInterrupts().
void me2110::_tmPushISR(uint8_t kind, uint8_t idx, double a, double b, unsigned long t)
{
    uint8_t next = (uint8_t)((_tmHead + 1) % TM_RING);
    if (next == _tmTail) { _tmDropped++; _sdDropped++; return; }   // ring full: drop, report in the next snapshot
    volatile TmEvent &e = _tmRingBuf[_tmHead];
    e.t = t; e.kind = kind; e.idx = idx; e.a = a; e.b = b;
    _tmHead = next;
}

// Sandbox commands start with 0x1E. Bytes the sketch is waiting to read are never consumed:
// a byte is taken only when it starts a command, or belongs to one already started.
void me2110::_tmListen()
{
    while (Serial.available() > 0) {
        if (!_tmInCmd) {
            if (Serial.peek() != RS) return;
            Serial.read();
            _tmInCmd = true; _tmCmdLen = 0;
            continue;
        }
        int c = Serial.read();
        if (c < 0) return;
        if (c == '\n' || c == '\r') { _tmCmd[_tmCmdLen] = 0; _tmInCmd = false; _tmCommand(); continue; }
        if (_tmCmdLen < sizeof(_tmCmd) - 1) _tmCmd[_tmCmdLen++] = (char)c;
    }
}

void me2110::_tmCommand()
{
    if (_tmCmd[0] != '?') return;
    switch (_tmCmd[1]) {
        case 'H':
            _tmHello();
            break;
        case 'S': {
            long ms = atol(_tmCmd + 2);
            if (ms <= 0) ms = 50;
            if (ms < 20) ms = 20;
            if (ms > 1000) ms = 1000;
            _tmPeriod = (unsigned long)ms;
            if (!_tmStreaming && _sdState != 2) {
                // Start from the current values so the first frames are not a burst of old changes.
                // While the card is logging, change tracking is already running and stays as is.
                for (uint8_t i = 0; i < _tmWN; i++) _tmW[i].last = _tmRead(i);
                for (int m = 1; m <= 2; m++) { _tmSentDir[m] = _reqMotDir[m]; _tmSentSpd[m] = _reqMotSpd[m]; }
                for (int d = 1; d <= 4; d++) _tmSentDigi[d] = _reqDigi[d];
                noInterrupts(); _tmTail = _tmHead; interrupts();
            }
            if (!_tmStreaming) {
                _tmDropped = 0;
                _tmStreaming = true;
                _tmLastSnap = millis() - _tmPeriod;   // snapshot on the next library call
            }
            break;
        }
        case 'X':
            _tmStreaming = false;
            break;
    }
}

void me2110::_tmFlushEvents()
{
    char f[96];
    while (true) {
        noInterrupts();
        if (_tmTail == _tmHead) { interrupts(); return; }
        TmEvent e;
        e.t = _tmRingBuf[_tmTail].t; e.kind = _tmRingBuf[_tmTail].kind; e.idx = _tmRingBuf[_tmTail].idx;
        e.a = _tmRingBuf[_tmTail].a; e.b = _tmRingBuf[_tmTail].b;
        _tmTail = (uint8_t)((_tmTail + 1) % TM_RING);
        interrupts();
        int n = snprintf(f, sizeof(f), "%cE %lu ", RS, e.t);
        switch (e.kind) {
            case 'W': {
                const char tag = e.idx < _tmWN ? _tmW[e.idx].tag : 'i';
                n += snprintf(f + n, sizeof(f) - n, "w%u=", e.idx);
                n += putNum(f + n, sizeof(f) - n, e.a, tag);
                f[n++] = '>';
                n += putNum(f + n, sizeof(f) - n, e.b, tag);
                break;
            }
            case 'M': n += snprintf(f + n, sizeof(f) - n, "m%u=%d,%d", e.idx, (int)e.a, (int)e.b); break;
            case 'O': n += snprintf(f + n, sizeof(f) - n, "o%u=%d", e.idx, (int)e.a); break;
            case 'G': n += snprintf(f + n, sizeof(f) - n, "g=%d", (int)e.a); break;
            default: continue;
        }
        f[n++] = '\n';
        if (_tmStreaming) _tmSend(f, n);
#if ME2110_SDLOG
        if (_sdState == 2) _sdPut(f, n);
#endif
    }
}

// f must hold FRAME_MAX bytes. dropped is the d= count for the destination. Returns the length.
int me2110::_tmFormatSnapshot(char *f, unsigned long now, unsigned long dropped)
{
    int n = 0;
    const int trackRaw = digitalRead(_trackIn) == LOW ? 1 : 0;   // shorted = closed; a pin read, not a sensor
    noInterrupts();
    const bool gate = _gateOpen, comp = _compMode;
    const long enc = _encCount; const int encDir = _encDir;
    interrupts();
    n += snprintf(f + n, FRAME_MAX - n, "%cS %lu c=%d g=%d tr=%d o=%d,%d,%d,%d m1=%d,%d m2=%d,%d b=",
                  RS, now, comp ? 1 : 0, gate ? 1 : 0, trackRaw,
                  _reqDigi[1], _reqDigi[2], _reqDigi[3], _reqDigi[4],
                  _reqMotDir[1], _reqMotSpd[1], _reqMotDir[2], _reqMotSpd[2]);
    for (int i = 1; i <= 9; i++) {
        if (i > 1) f[n++] = ',';
        if (_tmBtn[i] == -32768) f[n++] = '-'; else n += snprintf(f + n, FRAME_MAX - n, "%d", _tmBtn[i]);
    }
    if (_tmUs == -32768) n += snprintf(f + n, FRAME_MAX - n, " u=-"); else n += snprintf(f + n, FRAME_MAX - n, " u=%d@%lu", _tmUs, now - _tmUsT);
    if (_tmLidar == -32768) n += snprintf(f + n, FRAME_MAX - n, " l=-"); else n += snprintf(f + n, FRAME_MAX - n, " l=%d@%lu", _tmLidar, now - _tmLidarT);
    if (_tmPot == -32768) n += snprintf(f + n, FRAME_MAX - n, " p=-"); else n += snprintf(f + n, FRAME_MAX - n, " p=%d", _tmPot);
    n += snprintf(f + n, FRAME_MAX - n, " e=%ld,%d w=", enc, encDir);
    for (uint8_t i = 0; i < _tmWN && n < FRAME_MAX - 48; i++) {
        if (i) f[n++] = ',';
        n += putNum(f + n, FRAME_MAX - n, _tmW[i].last, _tmW[i].tag);
    }
    n += snprintf(f + n, FRAME_MAX - n, " a=%lu d=%lu\n", _tmGap, dropped);
    return n;
}

// True inside an interrupt handler, an IntervalTimer callback included. The processor's IPSR
// register holds the number of the running interrupt, and 0 in setup() and loop().
static inline bool inInterrupt()
{
#if defined(__arm__)
    uint32_t n;
    __asm__ volatile("mrs %0, ipsr" : "=r" (n));
    return n != 0;
#else
    return hosttest_inInterrupt();   // extras/hosttest
#endif
}

// USB and card work runs only on library calls from setup() and loop(). A slow card in an interrupt
// handler would hold up the competition gate, and the handler may have landed in the middle of this
// service. A library call from an interrupt still does its own work, and the next call from loop()
// reports the output change. _tmBusy covers a library call from code that runs while the service
// waits on USB or the card, such as serialEvent().
void me2110::_tmServiceSlow()
{
    if (inInterrupt() || _tmBusy) return;
    _tmBusy = true;
    __asm__ volatile("" ::: "memory");   // keep the compiler from moving work outside the flag
    _tmServiceRun(millis());
    __asm__ volatile("" ::: "memory");
    _tmBusy = false;
}

void me2110::_tmServiceRun(unsigned long now)
{
    _tmGap = now - _tmLastCall;   // ms since the previous library call
    _tmLastCall = now;

#if ME2110_SDLOG
    if (_sdState == 1) _sdProbe();   // first library call after power-up: look for a card
#endif
    // With telemetry on, listen for the sandbox at most every 20 ms, whether or not streaming.
    if (_tmOn && now - _tmLastListen >= LISTEN_MS) { _tmLastListen = now; _tmListen(); }
    if (_tmStreaming && !Serial.dtr()) _tmStreaming = false;   // sandbox closed the port or USB unplugged
    if (!_tmStreaming && _sdState != 2) return;

    // Watched variables: an event on every change, timed by this library call. A number that keeps
    // changing sends one every NUM_WATCH_MS, so it cannot flood USB or fill the card. last stays at
    // the value sent, so the newest value follows as soon as the time is up.
    noInterrupts();
    for (uint8_t i = 0; i < _tmWN; i++) {
        const double v = _tmRead(i);
        if (v == _tmW[i].last) continue;
        const bool number = _tmW[i].tag != 'E' && _tmW[i].tag != 'b';
        if (number && now - _tmW[i].evMs < NUM_WATCH_MS) continue;
        _tmPushISR('W', i, _tmW[i].last, v, now);
        _tmW[i].last = v; _tmW[i].evMs = now;
    }
    // Commanded outputs: an event only when the command changes, not on every repeated call.
    for (int m = 1; m <= 2; m++) {
        if (_reqMotDir[m] != _tmSentDir[m] || _reqMotSpd[m] != _tmSentSpd[m]) {
            _tmSentDir[m] = _reqMotDir[m]; _tmSentSpd[m] = _reqMotSpd[m];
            _tmPushISR('M', m, _tmSentDir[m], _tmSentSpd[m], now);
        }
    }
    for (int d = 1; d <= 4; d++) {
        if (_reqDigi[d] != _tmSentDigi[d]) { _tmSentDigi[d] = _reqDigi[d]; _tmPushISR('O', d, _tmSentDigi[d], 0, now); }
    }
    interrupts();

    _tmFlushEvents();
    if (_tmStreaming && now - _tmLastSnap >= _tmPeriod) {
        _tmLastSnap = now;
        char f[FRAME_MAX];
        const int n = _tmFormatSnapshot(f, now, _tmDropped);
        if (_tmSend(f, n)) _tmDropped = 0;
    }
#if ME2110_SDLOG
    if (_sdState == 2) _sdService(now);
#endif
}

#else   // ME2110_TELEMETRY == 0: keep the class complete so the library still links

void me2110::_tmEnable(bool, const char *) {}
void me2110::_tmWatch(const char *, const volatile void *, uint8_t, char) {}
void me2110::_tmServiceSlow() {}
void me2110::_tmServiceRun(unsigned long) {}

#endif
