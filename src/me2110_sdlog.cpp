// me2110 SD logging: with a card in the Teensy 4.1's built-in slot at power-up, the library logs
// the session to RUN_nnnn.TXT in the same frames telemetry sends over USB (me2110_telemetry.cpp).
// The Logic Sandbox opens the file like a USB recording.
//
// Timing rules this file keeps (the method of SdFat's TeensySdioLogger example):
//   - The file is preallocated as one contiguous block, so writing never searches for free space.
//   - Frames go to a RAM ring buffer. One 512-byte sector is written per library call, and only
//     when the card reports idle. A sector write then takes about 5 to 11 us.
//   - Nothing else touches the card while logging: no sync(), no directory or FAT writes. The
//     card stays in one continuous multi-sector write for the whole session.
//   - Buffer full: the frame is dropped and counted (d= on the next snapshot, over= on #sd lines).
//
// Power can be cut at any time. Written sectors are already inside the file. The file's recorded
// size is the full preallocation, and the unwritten part was erased at open, so it reads as 0x00
// or 0xFF. At the next power-up the previous file is trimmed to its data.
//
// Lines only on the card (the sandbox skips them when plotting):
//   RS#sd open file=RUN_0003.TXT fat=32 mount_ms=41 erase_ms=12 prealloc=16777216 trimmed=RUN_0002.TXT:52224
//   RS#sd t=5000 wn=31 wmax_us=11 busy=2 over=0 hi=1024 gapmax=3
//     wn sectors written, wmax_us longest sector write, busy calls that found the card busy,
//     over frames dropped for a full buffer, hi most bytes waiting in the buffer, gapmax longest
//     time between library calls (ms). Counters run from the start of the file; gapmax and
//     wmax_us cover the 5 s since the previous #sd line.
//   RS#sd full    the preallocation is used up; logging stops after the buffer drains
#include "Arduino.h"
#include "me2110.h"

#if ME2110_SDLOG

#include <SD.h>
#include <RingBuf.h>
#include <stdio.h>
#include <string.h>

static constexpr char RS = 0x1E;
static constexpr int FRAME_MAX = 512;
static constexpr size_t RING = 32768;               // a multiple of 512, so sector writes never split
static constexpr uint32_t PREALLOC = ME2110_SDLOG_PREALLOC;
static constexpr unsigned long STATS_MS = 5000;

static FsFile sdFile;
static RingBuf<FsFile, RING> sdRing;
static char sdName[24];
static bool sdFull = false;
static uint32_t sdWn = 0, sdWmax = 0, sdBusy = 0, sdOver = 0, sdHi = 0, sdGapMax = 0;
static unsigned long sdLastStats = 0;

// Text frames never contain 0x00 or 0xFF, so a sector starting with either was never written.
static bool erasedSector(const uint8_t *s) { return s[0] == 0x00 || s[0] == 0xFF; }

// Highest n among RUN_nnnn.TXT in the card's root folder, 0 if none.
static int lastRunNumber()
{
    FsFile root = SD.sdfs.open("/");
    if (!root) return 0;
    int hi = 0;
    FsFile e;
    char nm[16];
    while (e.openNext(&root, O_RDONLY)) {
        if (!e.isDir() && e.getName(nm, sizeof(nm)) == 12 && strncasecmp(nm, "RUN_", 4) == 0 && strcasecmp(nm + 8, ".TXT") == 0) {
            const int n = atoi(nm + 4);
            if (n > hi) hi = n;
        }
        e.close();
    }
    root.close();
    return hi;
}

// The previous file still has its full preallocated size if power was cut, which is the normal
// way a session ends. Find its last written sector by binary search and give back the rest.
// Returns the trimmed size in bytes, or -1 if the file needed no trim or could not be trimmed.
static long trimPrevious(const char *name)
{
    FsFile f = SD.sdfs.open(name, O_RDWR);
    if (!f) return -1;
    uint32_t bgn, end;
    if (f.fileSize() != PREALLOC || !f.contiguousRange(&bgn, &end)) { f.close(); return -1; }
    static uint8_t buf[512];
    uint32_t lo = 0, hi = PREALLOC / 512;   // the first erased sector index is in [lo, hi]
    while (lo < hi) {
        const uint32_t mid = (lo + hi) / 2;
        if (!SD.sdfs.card()->readSector(bgn + mid, buf)) { f.close(); return -1; }
        if (erasedSector(buf)) hi = mid; else lo = mid + 1;
    }
    const long size = (long)lo * 512;
    const bool ok = f.truncate((uint64_t)size);
    f.close();
    return ok ? size : -1;
}

bool me2110::sdLogging()
{
    if (_sdState == 1) _tmServiceSlow();   // looks for the card, unless called from an interrupt during that check
    return _sdState == 2;
}

// Runs once, in the first library call after power-up. Every failure leaves logging off and the
// robot running as it would without a card.
void me2110::_sdProbe()
{
    _sdState = 0;
    const unsigned long t0 = millis();
    if (!SD.begin(BUILTIN_SDCARD)) {
        Serial.printf("me2110: no SD card, not logging (checked in %lu ms)\n", millis() - t0);
        return;
    }
    const unsigned long mountMs = millis() - t0;
    // exFAT records how much of a file holds data only when the file is synced, and syncing
    // during a run stalls the card. A power cut would leave an empty file, so exFAT is refused.
    if (SD.sdfs.fatType() == FAT_TYPE_EXFAT) {
        Serial.println("me2110: SD card is formatted exFAT, not logging. Use a card of 32 GB or less formatted FAT32.");
        return;
    }

    const int last = lastRunNumber();
    char prev[24] = "";
    long trimmed = -1;
    if (last > 0) { snprintf(prev, sizeof(prev), "RUN_%04d.TXT", last); trimmed = trimPrevious(prev); }
    if (last >= 9999) { Serial.println("me2110: SD card already holds RUN_9999.TXT, not logging. Move the RUN files off the card."); return; }

    snprintf(sdName, sizeof(sdName), "RUN_%04d.TXT", last + 1);
    if (!sdFile.open(sdName, O_RDWR | O_CREAT | O_EXCL)) {
        Serial.printf("me2110: SD card found but %s could not be created (write-protected or damaged card), not logging\n", sdName);
        return;
    }
    if (!sdFile.preAllocate(PREALLOC)) {
        sdFile.remove();
        Serial.println("me2110: SD card found but it is full or too fragmented, not logging. Move files off the card or reformat it.");
        return;
    }
    // Erase the reserved space so the end of the data can be found after a power cut.
    const unsigned long t1 = millis();
    uint32_t bgn, end;
    const bool erased = sdFile.contiguousRange(&bgn, &end) && SD.sdfs.card()->erase(bgn, end);
    const unsigned long eraseMs = millis() - t1;

    sdRing.begin(&sdFile);
    sdFull = false;
    sdWn = sdWmax = sdBusy = sdOver = sdHi = sdGapMax = 0;
    _sdDropped = 0;
    _sdState = 2;
    _sdHelloDue = false;
    _sdLastSnap = millis() - ME2110_SDLOG_MS;   // snapshot on the next library call
    sdLastStats = millis();

    // Start tracking changes from the current values, as a USB start does.
    noInterrupts();
    for (uint8_t i = 0; i < _tmWN; i++) _tmW[i].last = _tmRead(i);
    for (int m = 1; m <= 2; m++) { _tmSentDir[m] = _reqMotDir[m]; _tmSentSpd[m] = _reqMotSpd[m]; }
    for (int d = 1; d <= 4; d++) _tmSentDigi[d] = _reqDigi[d];
    if (!_tmStreaming) _tmTail = _tmHead;
    interrupts();

    char f[FRAME_MAX];
    int n = _tmFormatHello(f);
    _sdPut(f, n);
    n = snprintf(f, sizeof(f), "%c#sd open file=%s fat=%d mount_ms=%lu erase_ms=%lu%s prealloc=%lu",
                 RS, sdName, (int)SD.sdfs.fatType(), mountMs, eraseMs, erased ? "" : " erase=failed", (unsigned long)PREALLOC);
    if (trimmed >= 0) n += snprintf(f + n, sizeof(f) - n, " trimmed=%s:%ld", prev, trimmed);
    f[n++] = '\n';
    _sdPut(f, n);

    Serial.printf("me2110: SD card found, logging to %s\n", sdName);
}

// Queue one frame for the card. Never waits: a frame that does not fit is dropped and counted.
bool me2110::_sdPut(const char *buf, int len)
{
    if (sdFull || sdRing.bytesFree() < (size_t)len) { sdOver++; _sdDropped++; return false; }
    sdRing.write((const void *)buf, (size_t)len);
    return true;
}

// Called at the end of every library call while logging, after events are queued.
void me2110::_sdService(unsigned long now)
{
    char f[FRAME_MAX];
    int n;
    if (_tmGap > sdGapMax) sdGapMax = _tmGap;

    if (_sdHelloDue) {   // setup() registered a watch or called telemetry() after the card opened
        _sdHelloDue = false;
        n = _tmFormatHello(f);
        _sdPut(f, n);
    }
    if (now - _sdLastSnap >= ME2110_SDLOG_MS) {
        _sdLastSnap = now;
        n = _tmFormatSnapshot(f, now, _sdDropped);
        if (_sdPut(f, n)) _sdDropped = 0;
    }
    if (now - sdLastStats >= STATS_MS) {
        sdLastStats = now;
        n = snprintf(f, sizeof(f), "%c#sd t=%lu wn=%lu wmax_us=%lu busy=%lu over=%lu hi=%lu gapmax=%lu\n",
                     RS, now, (unsigned long)sdWn, (unsigned long)sdWmax, (unsigned long)sdBusy,
                     (unsigned long)sdOver, (unsigned long)sdHi, (unsigned long)sdGapMax);
        _sdPut(f, n);
        sdWmax = 0; sdGapMax = 0;
    }

    // At most one sector per library call, and only when the card is idle.
    const size_t used = sdRing.bytesUsed();
    if (used > sdHi) sdHi = used;
    if (used >= 512) {
        if (sdFile.isBusy()) sdBusy++;
        else {
            const uint32_t t = micros();
            if (sdRing.writeOut(512) != 512) {
                _sdState = 0;
                Serial.println("me2110: SD card write failed, logging stopped. The file holds everything up to this point.");
                return;
            }
            const uint32_t d = micros() - t;
            if (d > sdWmax) sdWmax = d;
            sdWn++;
        }
    }

    // Leave room for the buffer to drain into the reserved space.
    if (!sdFull && sdFile.curPosition() + sdRing.bytesUsed() + 1024 > PREALLOC) {
        n = snprintf(f, sizeof(f), "%c#sd full\n", RS);
        _sdPut(f, n);
        sdFull = true;
        Serial.println("me2110: SD log file is full, logging stops. Power-cycle to start a new file.");
    }
    if (sdFull && sdRing.bytesUsed() < 512) _sdState = 0;   // drained: stop
}

#else   // ME2110_SDLOG == 0

bool me2110::sdLogging() { return false; }
#if ME2110_TELEMETRY
void me2110::_sdProbe() {}
void me2110::_sdService(unsigned long) {}
bool me2110::_sdPut(const char *, int) { return false; }
#endif

#endif
