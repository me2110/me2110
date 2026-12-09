#pragma once
#include "Arduino.h"
template<class F, size_t N> class RingBuf : public Print { public: void begin(F*){} size_t bytesFree() const {return N;} size_t bytesUsed() const {return 0;}
  size_t write(const void*, size_t n){return n;} size_t write(const char*){return 0;} size_t write(const uint8_t*,size_t n) override {return n;} size_t write(uint8_t) override {return 1;} size_t writeOut(size_t n){return n;} };
