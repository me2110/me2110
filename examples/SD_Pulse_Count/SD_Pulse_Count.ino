// SD logging bench test 4: counts pulses on input 4 so the count can be checked against the
// pulses sent. Logs to the SD card when one is in the slot (me2110 v1.3.0).
// Send 200 high pulses of 10 ms, 500 ms apart, into input 4 from a second board.
#include <me2110.h>

me2110 robot;
int pulses = 0;
int last = 0;
unsigned long lastPrint = 0;

void setup() {
  Serial.begin(9600);
  robot.telemetry(true);
  robot.watch("pulses", pulses);
  if (robot.sdLogging()) Serial.println("Logging to the SD card");
}

void loop() {
  int now = robot.readButton(4);
  if (now == 1 && last == 0) pulses = pulses + 1;
  last = now;
  if (millis() - lastPrint >= 1000) {
    lastPrint = millis();
    Serial.print("pulses: ");
    Serial.println(pulses);
  }
}
