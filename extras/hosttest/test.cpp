#include "me2110.h"
#include <functional>
#include <vector>
#include <string>
#include <sstream>
#include <cstdio>
extern unsigned long long g_us; void step(unsigned long long);
extern std::function<int(int, unsigned long long)> g_pinLevel; extern double g_distCm; extern bool g_usPlugged, g_lidarPlugged; extern int g_lidarMm, g_i2cReads;
extern std::string g_usbIn, g_usbOut; extern bool g_usbOpen; extern std::function<void()> g_usbIsr; extern bool g_studentIsr; extern int g_sdBegins;
me2110 robot;
enum Phase { WAITING, DRIVING };
static int wNumber = 0; static bool wFlag = false; static Phase wPhase = WAITING;
static int fails = 0;
static void ok(bool c, const char *fmt, ...) { va_list a; va_start(a, fmt); printf(c ? "  ok    " : "  FAIL  "); vprintf(fmt, a); printf("\n"); va_end(a); if (!c) fails++; }
struct Win { unsigned long long a, b; };          // closed from a to b, in ms
static std::vector<Win> sw4;
static void closures(std::vector<Win> w) { sw4 = w; }
static unsigned long ms() { return (unsigned long)(g_us / 1000); }
// read switch 4 every loopMs until endMs; returns how many separate closures the sketch saw (0 -> 1 changes)
static int countClosures(unsigned long endMs, unsigned long loopMs, unsigned long skipFrom = 0, unsigned long skipTo = 0) {
  int n = 0, last = robot.readButton(4);
  while (ms() < endMs) { step(loopMs * 1000ULL); if (skipTo && ms() >= skipFrom && ms() < skipTo) continue; int v = robot.readButton(4); if (v && !last) n++; last = v; }
  return n;
}
int main() {
  const bool fast = ME2110_FAST_INPUTS;
  printf("build: ME2110_FAST_INPUTS=%d\n", (int)fast);
  g_pinLevel = [](int p, unsigned long long us) { if (p != 27) return 1; unsigned long long t = us; for (auto &w : sw4) if (t >= w.a * 1000 && t < w.b * 1000) return 0; return 1; };   // D27 = switch 4, LOW = closed
  step(300000);
  printf("card check\n");
  g_studentIsr = true; robot.digital(2, 1); const bool logging = robot.sdLogging(); g_studentIsr = false;
  ok(g_sdBegins == 0 && !logging, "library calls from an interrupt do not look for the card (%d)", g_sdBegins);
  robot.digital(2, 0); ok(g_sdBegins == 1, "the next call from loop() does (%d)", g_sdBegins);
  robot.debounceInputs(5);

  printf("switches\n");
  unsigned long t = ms() + 100;
  closures({{t + 12, t + 22}});                                   // one 10 ms closure, between two reads of a 30 ms loop
  int n = countClosures(t + 300, 30);
  ok(fast ? n == 1 : true, "10 ms closure, loop() every 30 ms, window 5: seen %d time(s)%s", n, fast ? "" : " (v1.2.0 behavior, for comparison)");
  t = ms() + 100; closures({{t + 12, t + 15}});                   // 3 ms: bounce
  n = countClosures(t + 300, 30);
  ok(n == 0 || !fast, "3 ms closure is ignored as bounce: seen %d", n);
  t = ms() + 100; closures({{t + 10, t + 11}, {t + 12, t + 13}, {t + 14, t + 15}, {t + 16, t + 200}});   // bouncing, then held
  n = countClosures(t + 400, 1);
  ok(n == 1, "contact bounce then held closed, loop() every 1 ms: one closure (%d)", n);
  t = ms() + 100; closures({{t + 10, t + 200}});
  countClosures(t + 100, 7); ok(robot.readButton(4) == 1, "held closed reads 1");
  countClosures(t + 250, 7); ok(robot.readButton(4) == 0, "released reads 0");
  t = ms() + 100; closures({{t + 300, t + 310}});                 // closure while the sketch is not reading this switch
  n = countClosures(t + 900, 10, t + 50, t + 600);
  ok(n == 0, "closure while the sketch was not reading the switch is not reported late (%d)", n);
  t = ms() + 100; closures({{t + 30, t + 40}, {t + 130, t + 140}, {t + 230, t + 240}});
  n = countClosures(t + 400, 45);
  ok(fast ? n == 3 : true, "three 10 ms closures 100 ms apart, loop() every 45 ms: seen %d", n);
  // two reads of the same switch in one slow pass must both see a short closure, once
  robot.debounceInputs(15);
  for (unsigned long loopMs : {5UL, 30UL, 100UL}) {
    int first = 0, second = 0;
    for (int k = 0; k < 40; k++) {
      t = ms() + 200 + k * 7; closures({{t, t + 25}});
      int lastA = robot.readButton(4), lastB = lastA;
      while (ms() < t + 300) { const int a = robot.readButton(4); step(100); const int b = robot.readButton(4); if (a && !lastA) first++; if (b && !lastB) second++; lastA = a; lastB = b; step(loopMs * 1000ULL); }
    }
    ok(fast ? first == 40 && second == 40 : true, "25 ms closure read twice per pass, loop() every %lu ms, window 15: first read saw %d of 40, second saw %d", loopMs, first, second);
  }
  robot.debounceInputs(0);
  t = ms() + 50; closures({{t + 10, t + 11}, {t + 12, t + 13}, {t + 14, t + 100}});
  { int edges = 0, last = robot.readButton(4); while (ms() < t + 150) { step(100); int v = robot.readButton(4); if (v && !last) edges++; last = v; } ok(edges == 3, "debounceInputs(0): raw reads show every bounce (%d closures from 3 contacts)", edges); }

  printf("ultrasonic\n");
  g_distCm = 100; step(500000);
  unsigned long long t0 = g_us; int d = robot.readUltrasonic(); double firstMs = (g_us - t0) / 1000.0;
  ok(d >= 99 && d <= 100, "first read waits for the echo and returns %d cm (%.1f ms)", d, firstMs);
  double worst = 0; int loops = 0; t0 = g_us;
  while (g_us - t0 < 1000000) { unsigned long long a = g_us; d = robot.readUltrasonic(); double c = (g_us - a) / 1000.0; if (c > worst) worst = c; step(1000); loops++; }
  ok(fast ? worst < 0.2 : true, "polling for 1 s: longest call %.3f ms, %d loops, reading %d cm", worst, loops, d);
  g_distCm = 30; for (int i = 0; i < 150; i++) { d = robot.readUltrasonic(); step(1000); }
  ok(d >= 29 && d <= 30, "target moved to 30 cm: reads %d cm within 150 ms", d);
  g_distCm = -1; for (int i = 0; i < 200; i++) { d = robot.readUltrasonic(); step(1000); }
  ok(d == -1, "nothing in range: reads %d within 200 ms", d);
  g_distCm = 50; for (int i = 0; i < 200; i++) { d = robot.readUltrasonic(); step(1000); }
  ok(d >= 49 && d <= 50, "target back at 50 cm: reads %d", d);
  g_usPlugged = false; worst = 0; for (int i = 0; i < 300; i++) { unsigned long long a = g_us; d = robot.readUltrasonic(); double c = (g_us - a) / 1000.0; if (c > worst) worst = c; step(1000); }
  ok(d == -1 && (fast ? worst < 0.2 : true), "sensor unplugged: reads %d, longest call %.3f ms", d, worst);
  g_usPlugged = true; g_distCm = 80; step(1000000);
  t0 = g_us; d = robot.readUltrasonic(); ok(d >= 79 && d <= 80, "read after a 1 s pause waits for a fresh echo: %d cm (%.1f ms)", d, (g_us - t0) / 1000.0);

  printf("LIDAR\n");
  g_lidarMm = 500; t0 = g_us; d = robot.readLIDAR();
  ok(d == 500, "first read starts the sensor and returns %d mm (%.0f ms)", d, (g_us - t0) / 1000.0);
  worst = 0; loops = 0; t0 = g_us; g_i2cReads = 0;
  while (g_us - t0 < 1000000) { unsigned long long a = g_us; d = robot.readLIDAR(); double c = (g_us - a) / 1000.0; if (c > worst) worst = c; step(1000); loops++; }
  ok(fast ? worst < 1.0 : true, "polling for 1 s: longest call %.3f ms, %d loops, %d bus checks, reading %d mm", worst, loops, g_i2cReads, d);
  g_lidarMm = 120; for (int i = 0; i < 80; i++) { d = robot.readLIDAR(); step(1000); }
  ok(d == 120, "target moved to 120 mm: reads %d within 80 ms", d);
  g_lidarMm = 8190; for (int i = 0; i < 80; i++) { d = robot.readLIDAR(); step(1000); }
  ok(d == 8190, "nothing reflected: passes 8190 through (%d)", d);
  g_lidarPlugged = false; for (int i = 0; i < 300; i++) { d = robot.readLIDAR(); step(1000); }
  ok(d == -1, "sensor unplugged: reads %d", d);
  g_lidarPlugged = true; g_lidarMm = 640; for (int i = 0; i < 1500; i++) { d = robot.readLIDAR(); step(1000); }
  ok(fast ? d == 640 : true, "sensor plugged back in: recovers without a power cycle (%d)", d);
  step(1000000); t0 = g_us; d = robot.readLIDAR();
  ok(d == 640, "read after a 1 s pause waits for a fresh measurement: %d mm (%.0f ms)", d, (g_us - t0) / 1000.0);

  printf("new-reading checks\n");
  if (fast) {
    int n = 0, copies = 0, misses = 0; double slowest = 0;
    // run for a time with loop() every 1 ms; returns how many times the check was true
    auto usRun = [&](unsigned long forMs) { n = misses = 0; slowest = 0; unsigned long end = ms() + forMs;
      while (ms() < end) { unsigned long long a = g_us; bool r = robot.ultrasonicReady(); double c = (g_us - a) / 1000.0; if (c > slowest) slowest = c; if (r) { n++; if (robot.readUltrasonic() < 0) misses++; } step(1000); } return n; };
    auto liRun = [&](unsigned long forMs) { n = misses = 0; slowest = 0; unsigned long end = ms() + forMs;
      while (ms() < end) { unsigned long long a = g_us; bool r = robot.lidarReady(); double c = (g_us - a) / 1000.0; if (c > slowest) slowest = c; if (r) { n++; if (robot.readLIDAR() < 0) misses++; } step(1000); } return n; };
    g_usPlugged = true; g_distCm = 80; step(1000000);
    ok(robot.ultrasonicReady() && abs(robot.readUltrasonic() - 80) <= 1, "first check after a pause waits for a measurement and is true");
    ok(!robot.ultrasonicReady(), "checked again at once: false");
    usRun(6000); ok(n >= 95 && n <= 101 && misses == 0 && slowest < 0.2, "the check alone keeps the sensor going: %d new readings in 6 s, slowest check %.3f ms", n, slowest);
    { int seen = 0, d1 = 0, last = 0; for (int i = 0; i < 6000; i++) { g_distCm = 50 + (ms() / 60) % 100; d1 = robot.readUltrasonic(); if (robot.ultrasonicReady()) { if (seen && d1 == last) copies++; last = d1; seen++; } step(1000); }
      ok(seen >= 95 && seen <= 101 && copies == 0, "read first, then check: %d new readings in 6 s, %d copies", seen, copies); }
    g_distCm = -1; usRun(200); usRun(6000); ok(misses == n && n >= 95 && n <= 101, "nothing in range: each missed echo counts once (%d in 6 s)", misses);
    step(1000000); n = 0; for (int i = 0; i < 50; i++) { if (robot.ultrasonicReady()) n++; step(1000); } ok(n == 1, "missed echo on the first ping after a pause counts once, not again when the late echo ends (%d)", n);
    g_usPlugged = false; usRun(200); usRun(6000); ok(misses == n && n >= 95 && n <= 101, "unplugged: misses arrive at the measurement rate (%d in 6 s)", misses);
    g_usPlugged = true; g_distCm = 80; usRun(200);
    n = 0; for (int i = 0; i < 10; i++) { step(300000); if (robot.ultrasonicReady()) n++; } ok(n == 10, "loop() every 300 ms: every check has a new reading (%d of 10)", n);
    g_lidarPlugged = true; g_lidarMm = 500; step(1000000); ok(robot.lidarReady(), "LIDAR: first check after a pause waits for a measurement and is true"); ok(!robot.lidarReady(), "LIDAR: checked again at once: false");
    liRun(3300); ok(n >= 95 && n <= 101 && misses == 0 && slowest < 1.0, "LIDAR: the check alone keeps the sensor going: %d new readings in 3.3 s, slowest check %.3f ms", n, slowest);
    g_lidarPlugged = false; liRun(100); liRun(3300); ok(misses == n && n >= 90 && n <= 101, "LIDAR unplugged: misses arrive at the measurement rate (%d in 3.3 s)", misses);
    g_lidarPlugged = true; liRun(1500); liRun(330); ok(n >= 9 && misses == 0, "LIDAR plugged back in: new readings resume (%d in 330 ms)", n);
  } else {
    ok(robot.ultrasonicReady() && robot.ultrasonicReady() && robot.lidarReady() && robot.lidarReady(), "v1.2.0 behavior: always true, because each read makes its own measurement");
  }

  printf("competition gate with the shared tick\n");
  robot.debounceInputs(5); robot.competitionMode(true); robot.competitionMode(true);
  ok(robot.competitionMode(), "competition mode on, called twice");
  printf("telemetry\n");
  g_usbOpen = true; robot.telemetry(true); robot.watch("number", wNumber); robot.watch("flag", wFlag); robot.watch("phase", wPhase);
  g_usbIn = "\x1E?S 50\n"; step(30000); robot.encoderCount(); step(30000); g_usbOut.clear();
  for (int i = 0; i < 1000; i++) { wNumber++; wFlag = !wFlag; wPhase = wFlag ? DRIVING : WAITING; robot.encoderCount(); step(1000); }
  const int sent = wNumber; step(20000); robot.encoderCount();
  { int e[3] = {0, 0, 0}; std::string last, line; std::istringstream in(g_usbOut);
    while (std::getline(in, line)) for (int w = 0; w < 3; w++) { const std::string k = " w" + std::to_string(w) + "="; if (line[1] == 'E' && line.find(k) != std::string::npos) { e[w]++; if (!w) last = line.substr(line.find('>') + 1); } }
    ok(e[0] >= 45 && e[0] <= 52, "number changing every 1 ms for 1 s: %d events", e[0]);
    ok(last == std::to_string(sent), "its final value is still sent (%s)", last.c_str());
    ok(e[1] == 1000 && e[2] == 1000, "bool and enum: every change sent (%d, %d)", e[1], e[2]); }
  { g_usbOut.clear(); int depth = 0, nested = 0, level = 0;
    g_usbIsr = [&] { if (depth) { nested++; return; } depth++; g_studentIsr = true; level = !level; robot.digital(1, level); g_studentIsr = false; depth--; };
    for (int i = 0; i < 200; i++) { wFlag = !wFlag; robot.encoderCount(); step(1000); }
    g_usbIsr = nullptr; int bad = 0, o1 = 0; std::string line; std::istringstream in(g_usbOut);
    while (std::getline(in, line)) { if (line[0] != 0x1E || line.find('\x1E', 1) != std::string::npos) bad++; if (line.find(" o1=") != std::string::npos) o1++; }
    ok(!nested && !bad, "digital() from an interrupt during a frame: %d nested writes, %d broken frames", nested, bad);
    ok(o1 > 0, "its output changes are still reported (%d)", o1); }
  { step(100000); robot.encoderCount(); g_usbOut.clear(); step(100000);
    g_studentIsr = true; robot.moveMotor(1, 1, 200); g_studentIsr = false; const size_t during = g_usbOut.size();
    robot.encoderCount();
    ok(during == 0, "moveMotor() from an interrupt between frames writes nothing to USB (%d bytes)", (int)during);
    ok(g_usbOut.find(" m1=1,200\n") != std::string::npos, "the next call from loop() reports it"); }
  { g_usbOut.clear(); int calls = 0; g_usbIsr = [&] { if (calls++ < 50) robot.encoderCount(); };   // not an interrupt: serialEvent()
    step(100000); robot.encoderCount(); g_usbIsr = nullptr;
    ok(calls > 0 && calls < 5, "a library call from serialEvent() during a frame does not start another (%d writes)", calls); }
  printf(fails ? "\n%d FAILED\n" : "\nall passed\n", fails); return fails ? 1 : 0;
}
