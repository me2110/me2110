#include "Arduino.h"
#include "SD.h"
#include "Wire.h"
#include "VL53L0X.h"
#include <vector>
#include <string>
#include <functional>
#include <stdarg.h>
// ---- simulated world
unsigned long long g_us = 0;
void (*g_tick)() = nullptr; unsigned long g_tickPeriod = 0; unsigned long long g_nextTick = 0;
void (*g_echoISR)() = nullptr;
int g_echo = 0; long long g_echoRise = -1, g_echoFall = -1;   // scheduled edges, us
double g_distCm = 100; bool g_usPlugged = true;
std::function<int(int, unsigned long long)> g_pinLevel = [](int, unsigned long long){ return 1; };   // HIGH = open
bool g_inISR = false;
// lidar
bool g_lidarPlugged = true; bool g_lidarCont = false; unsigned long long g_lidarNextReady = 0; bool g_lidarReadyFlag = false; int g_lidarMm = 500; int g_i2cReads = 0;
static void events() {
  if (g_inISR) return; g_inISR = true;
  if (g_echoRise >= 0 && (long long)g_us >= g_echoRise) { g_echo = 1; g_echoRise = -1; if (g_echoISR) g_echoISR(); }
  if (g_echoFall >= 0 && (long long)g_us >= g_echoFall) { g_echo = 0; g_echoFall = -1; if (g_echoISR) g_echoISR(); }
  while (g_tick && g_us >= g_nextTick) { g_nextTick += g_tickPeriod; g_tick(); }
  if (g_lidarCont && g_lidarPlugged && g_us >= g_lidarNextReady) { g_lidarReadyFlag = true; g_lidarNextReady = g_us + 33000; }
  g_inISR = false;
}
void step(unsigned long long us) { while (us > 0) { unsigned long long d = us > 50 ? 50 : us; g_us += d; us -= d; events(); } }
unsigned long millis(){ return (unsigned long)(g_us/1000); } uint32_t micros(){ if (!g_inISR) step(1); return (uint32_t)g_us; }
void delay(unsigned long ms){ step((unsigned long long)ms*1000); } void delayMicroseconds(unsigned u){ step(u); }
int digitalRead(int p){ if (p == 35) return g_echo; return g_pinLevel(p, g_us); }
static int trigLevel = 0;
void digitalWrite(int p,int v){ if (p == 34) { if (trigLevel && !v && g_usPlugged) { g_echoRise = g_us + 450; g_echoFall = g_distCm < 0 ? g_echoRise + 38000 : g_echoRise + (long long)(g_distCm * 2 / 0.0343); } trigLevel = v; } }
void pinMode(int,int){} int analogRead(int){return 512;} void analogWrite(int,int){}
unsigned long pulseIn(int,int,unsigned long timeout){ // blocking model for the legacy build
  unsigned long long t0 = g_us; while (!g_echo && g_us - t0 < timeout) step(10); if (!g_echo) return 0; unsigned long long r = g_us; while (g_echo && g_us - r < timeout) step(10); return g_echo ? 0 : (unsigned long)(g_us - r); }
bool g_studentIsr = false; int g_sdBegins = 0; bool hosttest_inInterrupt(){ return g_inISR || g_studentIsr; }
void noInterrupts(){} void interrupts(){} int digitalPinToInterrupt(int p){return p;} void attachInterrupt(int p, void(*f)(), int){ if (p == 35) g_echoISR = f; }
int Print::printf(const char*, ...){ return 0; } size_t Print::println(const char*){ return 0;} size_t Print::print(const char*){return 0;}
std::string g_usbIn, g_usbOut; bool g_usbOpen = false; std::function<void()> g_usbIsr;   // g_usbIsr: an interrupt that lands during a USB write
int usb_serial_class::available(){return (int)g_usbIn.size();} int usb_serial_class::peek(){return g_usbIn.empty() ? -1 : (uint8_t)g_usbIn[0];} int usb_serial_class::read(){ int c = peek(); if (c >= 0) g_usbIn.erase(0, 1); return c; }
size_t usb_serial_class::write(const uint8_t *b, size_t n){ g_usbOut.append((const char *)b, n / 2); if (g_usbIsr) g_usbIsr(); g_usbOut.append((const char *)b + n / 2, n - n / 2); return n; }
int usb_serial_class::availableForWrite(){return g_usbOpen ? 4096 : 0;} bool usb_serial_class::dtr(){return g_usbOpen;} void usb_serial_class::begin(long){}
usb_serial_class Serial; TwoWire Wire; void TwoWire::begin(){}
bool IntervalTimer::begin(void(*f)(), unsigned long us){ g_tick = f; g_tickPeriod = us; g_nextTick = g_us + us; return true; } void IntervalTimer::end(){ g_tick = nullptr; }
bool VL53L0X::init(bool){ step(g_lidarPlugged ? 40000 : 2000); g_lidarCont = false; return g_lidarPlugged; } void VL53L0X::setTimeout(uint16_t){}
void VL53L0X::startContinuous(uint32_t){ g_lidarCont = true; g_lidarReadyFlag = false; g_lidarNextReady = g_us + 33000; }
uint8_t VL53L0X::readReg(uint8_t){ g_i2cReads++; step(120); if (!g_lidarPlugged) { last_status = 2; return 0xFF; } last_status = 0; return g_lidarReadyFlag ? 0x04 : 0; }
uint16_t VL53L0X::readRangeContinuousMillimeters(){ unsigned long long t0 = g_us; while (!g_lidarReadyFlag) { if (!g_lidarPlugged || g_us - t0 > 50000) { last_status = g_lidarPlugged ? 0 : 2; return 65535; } step(100); } step(300); g_lidarReadyFlag = false; last_status = 0; return (uint16_t)g_lidarMm; }
uint16_t VL53L0X::readRangeSingleMillimeters(){ if (!g_lidarPlugged) { step(50000); return 65535; } step(33000); return (uint16_t)g_lidarMm; } bool VL53L0X::timeoutOccurred(){ return false; }
SdCard g_sdcard; SDClass SD; bool SDClass::begin(uint8_t){ g_sdBegins++; return false; }
bool SdCard::readSector(uint32_t, uint8_t*){return false;} bool SdCard::erase(uint32_t,uint32_t){ return true; }
FsFile SdFs::open(const char*, oflag_t){ return FsFile(); } SdCard* SdFs::card(){return &g_sdcard;} uint8_t SdFs::fatType() const {return 32;}
bool FsFile::open(const char*, oflag_t){return false;} bool FsFile::openNext(FsFile*, oflag_t){return false;} bool FsFile::isDir() const{return false;}
size_t FsFile::getName(char*,size_t){return 0;} void FsFile::close(){} uint64_t FsFile::fileSize() const{return 0;}
bool FsFile::contiguousRange(uint32_t*,uint32_t*){return false;} bool FsFile::truncate(uint64_t){return true;} bool FsFile::preAllocate(uint64_t){ return false;} bool FsFile::remove(){return true;}
bool FsFile::isBusy(){ return false; } uint64_t FsFile::curPosition() const{return 0;} FsFile::operator bool() const{return false;} size_t FsFile::write(const void*,size_t n){ return n; }
