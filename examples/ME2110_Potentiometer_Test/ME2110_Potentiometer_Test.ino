#include <me2110.h>
me2110 robot(1);

void setup() {

Serial.begin(9600);
}

void loop() {
    Serial.print("Potentiometer Value: ");
    Serial.print(robot.readPOT());
    Serial.println("");
}