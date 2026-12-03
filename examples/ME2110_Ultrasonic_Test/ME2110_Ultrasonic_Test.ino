#include <me2110.h>

me2110 robot(1);

const int sampleInterval = 100;  // Sample every 100ms

unsigned long previousMillis = 0;

void setup() {
  Serial.begin(9600);
  Serial.println("Ultrasonic Sensor Reading");
  Serial.println("----------------");
}

void loop() {
  unsigned long currentMillis = millis();
  
  // Check if it's time to take a reading
  if (currentMillis - previousMillis >= sampleInterval) {
    previousMillis = currentMillis;
        
    // Print raw sensor value
    Serial.print("Ultrasound Distance Value: ");
    Serial.print(robot.readUltrasonic());
    Serial.println(" cm");
  }
}