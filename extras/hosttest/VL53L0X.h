#pragma once
#include <stdint.h>
struct VL53L0X { enum regAddr { RESULT_INTERRUPT_STATUS = 0x13 }; uint8_t last_status = 0;
  bool init(bool io_2v8 = true); void setTimeout(uint16_t); void startContinuous(uint32_t period_ms = 0);
  uint8_t readReg(uint8_t reg); uint16_t readRangeContinuousMillimeters(); uint16_t readRangeSingleMillimeters(); bool timeoutOccurred(); };
