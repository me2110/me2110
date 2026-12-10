// me2110 v1.3.0 bench test, part 2: switch sampling and range sensor reads.
// Prints one line per second: passes of loop() per second, presses counted on switch 4,
// the ultrasonic reading and the LIDAR reading.
//
// Settings to change between tests:
const int DEBOUNCE_MS  = 5;     // 0 = raw reads (bounce shows as extra presses)
const int SLOW_LOOP_MS = 0;     // 100 = a slow loop(), to show that short presses are still counted
const bool READ_ULTRASONIC = true;
const bool READ_LIDAR      = true;

#include <me2110.h>

me2110 robot;
int presses = 0;          // closures counted on switch 4
int last = 0;
int us = -1;              // ultrasonic, cm
int lidar = -1;           // LIDAR, mm
unsigned long passes = 0;
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(9600);
  robot.debounceInputs(DEBOUNCE_MS);
  robot.telemetry(true);
  robot.watch("presses", presses);
}

void loop() {
  passes = passes + 1;

  int now = robot.readButton(4);
  if (now == 1 && last == 0) presses = presses + 1;
  last = now;

  if (READ_ULTRASONIC) us = robot.readUltrasonic();
  if (READ_LIDAR) lidar = robot.readLIDAR();

  if (SLOW_LOOP_MS > 0) delay(SLOW_LOOP_MS);

  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("passes/s ");
    Serial.print(passes);
    Serial.print("   presses ");
    Serial.print(presses);
    Serial.print("   ultrasonic ");
    Serial.print(us);
    Serial.print(" cm   LIDAR ");
    Serial.print(lidar);
    Serial.println(" mm");
    passes = 0;
  }
}
