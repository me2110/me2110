#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define INPUT_PULLDOWN 3
#define CHANGE 4
#define A0 14
#define A1 15
#define A2 16
#define A4 18
#define A5 19
unsigned long millis(); uint32_t micros(); void delay(unsigned long); void delayMicroseconds(unsigned);
int digitalRead(int); void digitalWrite(int,int); void pinMode(int,int); int analogRead(int); void analogWrite(int,int);
unsigned long pulseIn(int,int,unsigned long);
void noInterrupts(); void interrupts(); bool hosttest_inInterrupt();
int digitalPinToInterrupt(int); void attachInterrupt(int, void(*)(), int);
struct Print { virtual size_t write(uint8_t)=0; virtual size_t write(const uint8_t*b,size_t n){return n;}
  size_t write(const char*s){return 0;} int printf(const char*, ...) __attribute__((format(printf,2,3))); size_t println(const char*); size_t print(const char*); virtual ~Print(){} };
struct usb_serial_class : Print { size_t write(uint8_t){return 1;} size_t write(const uint8_t*, size_t) override; using Print::write; int available(); int peek(); int read(); int availableForWrite(); bool dtr(); void begin(long); };
extern usb_serial_class Serial;
struct IntervalTimer { bool begin(void(*)(), unsigned long); void end(); };
