#include <Wire.h>
#include "me2110.h"

me2110 robot;

bool sensorFound = false;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) { /* wait for serial, but don't block forever */ }

  Serial.println("=== ME2110 LIDAR Test ===");
  Serial.println();

  // Scan the I2C bus first so we know if the sensor is even there.
  // The me2110 library calls Wire.begin() lazily inside readLIDAR(),
  // so we call it here ourselves to scan up front.
  Wire.begin();
  Serial.println("Scanning I2C bus...");
  byte found = 0;
  for (byte addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.print("  Found device at 0x");
      if (addr < 0x10) Serial.print("0");
      Serial.println(addr, HEX);
      found++;
    }
  }

  if (found == 0) {
    Serial.println("  WARNING: No I2C devices found!");
    Serial.println("  Check VIN/GND power at the sensor, SDA/SCL wiring.");
    Serial.println("  The #3 Power Switch, by the power connectors, must be ON when the Teensy starts.");
    Serial.println();
    Serial.println("Stopped. Correct the wiring and upload again.");
    sensorFound = false;
  } else {
    Serial.print("  Total I2C devices found: ");
    Serial.println(found);
    Serial.println("  (VL53L0X should appear at 0x29)");
    Serial.println();
    Serial.println("Starting LIDAR reads:");
    sensorFound = true;
  }
}

void loop() {
  if (!sensorFound) {
    return;  // no sensor found, so there is nothing to read
  }

  int mm = robot.readLIDAR();

  if (mm < 0) {
    Serial.println("readLIDAR() returned -1. The #3 Power Switch, by the power connectors, must be ON.");
  } else {
    Serial.print(mm);
    Serial.println(" mm");
  }
}