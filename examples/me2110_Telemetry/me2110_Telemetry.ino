// me2110 telemetry example: a bumper-stop drive that the Logic Sandbox can watch live over USB.
//
// 1. Upload this sketch, then close the Arduino IDE Serial Monitor.
// 2. Open the Logic Sandbox in Chrome or Edge, go to Analysis > Hardware, and press Connect Teensy.
// 3. Close the track circuit. The board, the timeline and the STATE readout follow the robot.
// With a microSD card in the Teensy's slot, the same data is also saved to RUN_nnnn.TXT on the card
// (library v1.3.0). Open it with Open SD log on the same Hardware tab.
#include <me2110.h>

me2110 robot;

enum DriveState { WAIT, FORWARD, STOPPED };
DriveState driveState = WAIT;
unsigned long stateSince = 0;
int bumps = 0;

void enter(DriveState next) {
  driveState = next;
  stateSince = millis();
  Serial.print("DRIVE -> ");
  Serial.println(next == WAIT ? "WAIT" : next == FORWARD ? "FORWARD" : "STOPPED");
}

void setup() {
  Serial.begin(9600);
  robot.competitionMode(true);       // outputs run only while the track is closed
  robot.debounceInputs(10);          // a switch must hold steady 10 ms to count
  robot.telemetry(true);             // let the Logic Sandbox stream this robot
  robot.watch("driveState", driveState);
  robot.watch("bumps", bumps);
}

void loop() {
  int track = robot.trackCircuit();
  int bumper = robot.readButton(4);

  switch (driveState) {
    case WAIT:
      if (track == 1) enter(FORWARD);
      break;
    case FORWARD:
      if (bumper == 1) { bumps = bumps + 1; enter(STOPPED); }
      break;
    case STOPPED:
      if (millis() - stateSince >= 2000) enter(FORWARD);
      break;
  }

  if (driveState == FORWARD) robot.moveMotor(1, 1, 200);
  else robot.moveMotor(1, 1, 0);
}
