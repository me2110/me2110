#include <me2110.h>
me2110 robot(1);

void encHandler() {
  robot.doEncoder(); // wrapper function
}
void setup() {
  attachInterrupt(digitalPinToInterrupt(2), encHandler, CHANGE); // attach encoder channel 1
  attachInterrupt(digitalPinToInterrupt(3), encHandler, CHANGE); // attach encoder channel 2
  Serial.begin(9600);
}
void loop() {
    Serial.print("Encoder Count: ");
    Serial.print(robot.encoderCount());
    Serial.print("\tEncoder Direction: ");
    Serial.print(robot.encoderDir());
    Serial.println("\t");
}