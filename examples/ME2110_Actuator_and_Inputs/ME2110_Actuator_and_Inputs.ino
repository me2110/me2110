#include <me2110.h>
me2110 robot(1);

// Motor direction: 1 = forward, 2 = reverse
int direction = 1;

// Timing for 2‑second repeating cycle
unsigned long lastTime = 0;

// Track previous state so we only print when something changes
int lastPhase = -1;        // 0 = OFF phase, 1 = ON phase
int lastDirection = 0;     // remembers last printed motor direction
bool lastDI[10] = {false}; // for DI1..DI9 (index 0 unused)

void setup() {
  robot.competitionMode(1);
  robot.debounceInputs(15);
  Serial.begin(9600);
  delay(20);
  Serial.println("ME2110 Actuator & Input Test - Arduino");

  lastTime = millis();
}

void loop() {
    unsigned long now = millis();
    unsigned long elapsed = now - lastTime;

    // Phase within the 2-second cycle:
    //   0 = first 1 second (everything OFF)
    //   1 = next 1 second (everything ON)
    int phase = (elapsed < 1000) ? 0 : 1;

    // -------------------------
    // Phase 0: All outputs OFF
    // -------------------------
    if (phase == 0) {
      robot.digital(1, 0);
      robot.digital(2, 0);
      robot.digital(3, 0);
      robot.digital(4, 0);
      robot.moveMotor(1, 1, 0);
      robot.moveMotor(2, 1, 0);

      // Print once when we enter this phase
      if (phase != lastPhase) {
        Serial.println("Outputs OFF");
      }
    }

    // -------------------------
    // Phase 1: All outputs ON
    // -------------------------
    else {
      robot.digital(1, 1);
      robot.digital(2, 1);
      robot.digital(3, 1);
      robot.digital(4, 1);
      robot.moveMotor(1, direction, 255);
      robot.moveMotor(2, direction, 255);

      // Print only when phase starts OR direction changes
      if (phase != lastPhase) {
        Serial.print("Outputs Active, Motor Direction ");
        Serial.println(direction);
        lastDirection = direction;
      }
      else if (direction != lastDirection) {
        Serial.print("Motor Direction ");
        Serial.println(direction);
        lastDirection = direction;
      }
    }

    // Remember current phase
    lastPhase = phase;

    // -------------------------
    // Digital Input Reporting (edge‑triggered)
    //   DI1 = track activation circuit
    //   DI2 = encoder A           DI3 = encoder B
    //   DI4 = SPI1 SCK1 (D27)     DI5 = SPI1 MOSI1 (D26)
    //   DI6 = SPI1 MISO1 (D1)     DI7 = SPI1 CS1   (D0)
    //   DI8 = A0 (emergency)      DI9 = A1 (emergency)
    // -------------------------
    bool d1 = robot.readButton(1);
    bool d2 = robot.readButton(2);
    bool d3 = robot.readButton(3);
    bool d4 = robot.readButton(4);
    bool d5 = robot.readButton(5);
    bool d6 = robot.readButton(6);
    bool d7 = robot.readButton(7);
    bool d8 = robot.readButton(8);
    bool d9 = robot.readButton(9);

    // Only print when a DI changes value
    if (d1 != lastDI[1]) { Serial.println(d1 ? "DI1 ON" : "DI1 OFF"); lastDI[1] = d1; }
    if (d2 != lastDI[2]) { Serial.println(d2 ? "DI2 ON" : "DI2 OFF"); lastDI[2] = d2; }
    if (d3 != lastDI[3]) { Serial.println(d3 ? "DI3 ON" : "DI3 OFF"); lastDI[3] = d3; }
    if (d4 != lastDI[4]) { Serial.println(d4 ? "DI4 ON" : "DI4 OFF"); lastDI[4] = d4; }
    if (d5 != lastDI[5]) { Serial.println(d5 ? "DI5 ON" : "DI5 OFF"); lastDI[5] = d5; }
    if (d6 != lastDI[6]) { Serial.println(d6 ? "DI6 ON" : "DI6 OFF"); lastDI[6] = d6; }
    if (d7 != lastDI[7]) { Serial.println(d7 ? "DI7 ON" : "DI7 OFF"); lastDI[7] = d7; }
    if (d8 != lastDI[8]) { Serial.println(d8 ? "DI8 ON" : "DI8 OFF"); lastDI[8] = d8; }
    if (d9 != lastDI[9]) { Serial.println(d9 ? "DI9 ON" : "DI9 OFF"); lastDI[9] = d9; }

    // -------------------------
    // Restart 2-second cycle
    // -------------------------
    if (elapsed >= 2000) {
      lastTime = now;
      direction = (direction == 1) ? 2 : 1;
    }
}