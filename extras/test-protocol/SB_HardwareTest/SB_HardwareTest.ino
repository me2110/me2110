// State Builder hardware test
// Made with the ME2110 Logic Sandbox State Builder.
// 3 state machines run side by side. Every pass through loop() reads
// the inputs once, then each machine checks the arrows out of its current state.
#include <me2110.h>

me2110 robot;

// ---------- States: one list per machine ----------
// Declared above every function so the Arduino IDE can compile the functions that take a state.
enum SequenceState { SEQUENCE_IDLE, SEQUENCE_MOTOR_FWD, SEQUENCE_POT_SPEED, SEQUENCE_MOTOR_REV, SEQUENCE_ULTRASONIC, SEQUENCE_LIDAR, SEQUENCE_ENCODER, SEQUENCE_COUNT, SEQUENCE_DONE, SEQUENCE_FAULT };
SequenceState sequenceState = SEQUENCE_IDLE;  // SEQUENCE: current state
unsigned long sequenceSince = 0;  // SEQUENCE: millis() when that state began

enum BlinkState { BLINK_OFF, BLINK_ON };
BlinkState blinkState = BLINK_OFF;  // BLINK: current state
unsigned long blinkSince = 0;     // BLINK: millis() when that state began

enum CounterState { COUNTER_WAIT_PRESS, COUNTER_PRESSED };
CounterState counterState = COUNTER_WAIT_PRESS;  // COUNTER: current state
unsigned long counterSince = 0;   // COUNTER: millis() when that state began

// ---------- Inputs: read once at the top of every loop() ----------
int track = 0;                        // track circuit: 1 = closed, 0 = open
unsigned long trackChanged = 0;       // millis() when track circuit last opened or closed
int button4 = 0;                      // switch 4: 1 = closed, 0 = open
unsigned long button4Changed = 0;     // millis() when switch 4 last opened or closed
int button6 = 0;                      // switch 6: 1 = closed, 0 = open
int pot = 0;                          // potentiometer: 0 to 1023
int ultrasonic = 0;                   // ultrasonic distance in cm (-1 means no echo), averaged over 5 readings
int lidar = 0;                        // LIDAR distance in mm (-1 means a failed read)
int encoder = 0;                      // encoder count since power on

// ---------- Smoothing: moving average of the last 5 ultrasonic readings ----------
const int ULTRASONIC_AVG_N = 5;       // how many readings to average
int ultrasonicBuf[ULTRASONIC_AVG_N];  // the most recent readings
int ultrasonicCount = 0;              // readings stored so far, up to ULTRASONIC_AVG_N
int ultrasonicNext = 0;               // slot for the next reading
int ultrasonicFails = 0;              // failed reads in a row

// Store a new reading and return the average. Failed reads (-1) are skipped,
// and 5 failures in a row clear the average and return -1.
int smoothUltrasonic(int raw) {
  if (raw < 0) {
    ultrasonicFails = ultrasonicFails + 1;
    if (ultrasonicFails >= ULTRASONIC_AVG_N) ultrasonicCount = 0;
  } else {
    ultrasonicFails = 0;
    ultrasonicBuf[ultrasonicNext] = raw;
    ultrasonicNext = (ultrasonicNext + 1) % ULTRASONIC_AVG_N;
    if (ultrasonicCount < ULTRASONIC_AVG_N) ultrasonicCount = ultrasonicCount + 1;
  }
  if (ultrasonicCount == 0) return -1;
  long sum = 0;
  for (int i = 0; i < ultrasonicCount; i++) sum = sum + ultrasonicBuf[i];
  return sum / ultrasonicCount;
}

// ---------- Variables ----------
int presses = 0;
int encTarget = 0;
bool armed = false;

// Encoder: the library counts pulses from pins D2 and D3.
void encHandler() {
  robot.doEncoder();
}

// ========== Machine: SEQUENCE ==========
// Switch to a new state: restart its timer and run its one-time actions.
void enterSequence(SequenceState next) {
  sequenceState = next;
  sequenceSince = millis();
  switch (next) {
    case SEQUENCE_IDLE:
      Serial.println("SEQUENCE -> IDLE");
      presses = 0;
      armed = false;
      break;
    case SEQUENCE_MOTOR_FWD:
      Serial.println("SEQUENCE -> MOTOR_FWD");
      break;
    case SEQUENCE_POT_SPEED:
      Serial.println("SEQUENCE -> POT_SPEED");
      break;
    case SEQUENCE_MOTOR_REV:
      Serial.println("SEQUENCE -> MOTOR_REV");
      break;
    case SEQUENCE_ULTRASONIC:
      Serial.println("SEQUENCE -> ULTRASONIC");
      break;
    case SEQUENCE_LIDAR:
      Serial.println("SEQUENCE -> LIDAR");
      break;
    case SEQUENCE_ENCODER:
      Serial.println("SEQUENCE -> ENCODER");
      encTarget = encoder + 50;
      armed = true;
      break;
    case SEQUENCE_COUNT:
      Serial.println("SEQUENCE -> COUNT");
      break;
    case SEQUENCE_DONE:
      Serial.println("SEQUENCE -> DONE");
      Serial.print("Test complete. presses: ");
      Serial.println(presses);
      break;
    case SEQUENCE_FAULT:
      Serial.println("SEQUENCE -> FAULT");
      Serial.println("FAULT: encoder did not reach its target in 10 s");
      break;
  }
}

// Set this machine's outputs for the current state. Runs on every loop(),
// so competition mode can stop them the moment the track opens.
void outputsSequence() {
  switch (sequenceState) {
    case SEQUENCE_IDLE:
      robot.moveMotor(1, 1, 0);   // Motor 1 stopped
      robot.moveMotor(2, 1, 0);   // Motor 2 stopped
      robot.digital(1, 0);        // DO1 off
      robot.digital(2, 0);        // DO2 off
      robot.digital(4, 0);        // DO4 off
      break;
    case SEQUENCE_MOTOR_FWD:
      robot.moveMotor(1, 1, 150); // Motor 1 forward, speed 150
      robot.moveMotor(2, 1, 0);   // Motor 2 stopped
      robot.digital(1, 0);        // DO1 off
      robot.digital(2, 0);        // DO2 off
      robot.digital(4, 0);        // DO4 off
      break;
    case SEQUENCE_POT_SPEED:
      robot.moveMotor(1, 1, constrain(pot / 4, 0, 255));  // Motor 1 forward, speed pot / 4
      robot.moveMotor(2, 1, 0);   // Motor 2 stopped
      robot.digital(1, 1);        // DO1 on
      robot.digital(2, 0);        // DO2 off
      robot.digital(4, 0);        // DO4 off
      break;
    case SEQUENCE_MOTOR_REV:
      robot.moveMotor(1, 2, 150); // Motor 1 reverse, speed 150
      robot.moveMotor(2, 1, 0);   // Motor 2 stopped
      robot.digital(1, 0);        // DO1 off
      robot.digital(2, 0);        // DO2 off
      robot.digital(4, 0);        // DO4 off
      break;
    case SEQUENCE_ULTRASONIC:
      robot.moveMotor(1, 1, 0);   // Motor 1 stopped
      robot.moveMotor(2, 1, 120); // Motor 2 forward, speed 120
      robot.digital(1, 0);        // DO1 off
      robot.digital(2, 0);        // DO2 off
      robot.digital(4, 0);        // DO4 off
      break;
    case SEQUENCE_LIDAR:
      robot.moveMotor(1, 1, 0);   // Motor 1 stopped
      robot.moveMotor(2, 1, 0);   // Motor 2 stopped
      robot.digital(1, 0);        // DO1 off
      robot.digital(2, 1);        // DO2 on
      robot.digital(4, 0);        // DO4 off
      break;
    case SEQUENCE_ENCODER:
      robot.moveMotor(1, 1, 120); // Motor 1 forward, speed 120
      robot.moveMotor(2, 1, 0);   // Motor 2 stopped
      robot.digital(1, 0);        // DO1 off
      robot.digital(2, 0);        // DO2 off
      robot.digital(4, 0);        // DO4 off
      break;
    case SEQUENCE_COUNT:
      robot.moveMotor(1, 1, 0);   // Motor 1 stopped
      robot.moveMotor(2, 1, 0);   // Motor 2 stopped
      robot.digital(1, 0);        // DO1 off
      robot.digital(2, 0);        // DO2 off
      robot.digital(4, 0);        // DO4 off
      break;
    case SEQUENCE_DONE:
      robot.moveMotor(1, 1, 0);   // Motor 1 stopped
      robot.moveMotor(2, 1, 0);   // Motor 2 stopped
      robot.digital(1, 0);        // DO1 off
      robot.digital(2, 0);        // DO2 off
      robot.digital(4, 1);        // DO4 on
      break;
    case SEQUENCE_FAULT:
      robot.moveMotor(1, 1, 0);   // Motor 1 stopped
      robot.moveMotor(2, 1, 0);   // Motor 2 stopped
      robot.digital(1, 0);        // DO1 off
      robot.digital(2, 0);        // DO2 off
      robot.digital(4, 0);        // DO4 off
      break;
  }
}

// Check the arrows out of the current state. Runs on every loop().
void runSequence() {
  unsigned long timeInState = millis() - sequenceSince;  // ms in the current state
  // Arrows from ANY_STATE: checked first, on every loop(), whatever the current state
  // ANY_STATE -> IDLE: track open for 1000 ms
  if (track == 0 && millis() - trackChanged >= 1000 && sequenceState != SEQUENCE_IDLE) {
    enterSequence(SEQUENCE_IDLE);
    return;
  }
  switch (sequenceState) {
    case SEQUENCE_IDLE:
      // IDLE -> MOTOR_FWD: track closed for 100 ms
      if (track == 1 && millis() - trackChanged >= 100) {
        enterSequence(SEQUENCE_MOTOR_FWD);
      }
      break;
    case SEQUENCE_MOTOR_FWD:
      // MOTOR_FWD -> POT_SPEED: after 3 s
      if (timeInState >= 3000) {
        enterSequence(SEQUENCE_POT_SPEED);
      }
      break;
    case SEQUENCE_POT_SPEED:
      // POT_SPEED -> MOTOR_REV: switch 4 closed for 50 ms
      if (button4 == 1 && millis() - button4Changed >= 50) {
        enterSequence(SEQUENCE_MOTOR_REV);
      }
      break;
    case SEQUENCE_MOTOR_REV:
      // MOTOR_REV -> ULTRASONIC: switch 4 open and after 2 s
      if (button4 == 0 && timeInState >= 2000) {
        enterSequence(SEQUENCE_ULTRASONIC);
      }
      break;
    case SEQUENCE_ULTRASONIC:
      // ULTRASONIC -> LIDAR: ultrasonic < 15 cm
      if (ultrasonic >= 0 && ultrasonic < 15) {
        enterSequence(SEQUENCE_LIDAR);
      }
      break;
    case SEQUENCE_LIDAR:
      // LIDAR -> ENCODER: lidar < 100 mm
      if (lidar >= 0 && lidar < 100) {
        enterSequence(SEQUENCE_ENCODER);
      }
      break;
    case SEQUENCE_ENCODER:
      // ENCODER -> COUNT: encoder >= encTarget
      if (encoder >= encTarget) {
        enterSequence(SEQUENCE_COUNT);
      }
      // ENCODER -> FAULT: after 10 s
      else if (timeInState >= 10000) {
        enterSequence(SEQUENCE_FAULT);
      }
      break;
    case SEQUENCE_COUNT:
      // COUNT -> DONE: presses >= 3
      if (presses >= 3) {
        enterSequence(SEQUENCE_DONE);
      }
      break;
    case SEQUENCE_DONE:
      // no arrows out: the machine stays here
      break;
    case SEQUENCE_FAULT:
      // no arrows out: the machine stays here
      break;
  }
}

// ========== Machine: BLINK ==========
// Switch to a new state: restart its timer and run its one-time actions.
void enterBlink(BlinkState next) {
  blinkState = next;
  blinkSince = millis();
  switch (next) {
    case BLINK_OFF:
      Serial.println("BLINK -> OFF");
      break;
    case BLINK_ON:
      Serial.println("BLINK -> ON");
      break;
  }
}

// Set this machine's outputs for the current state. Runs on every loop(),
// so competition mode can stop them the moment the track opens.
void outputsBlink() {
  switch (blinkState) {
    case BLINK_OFF:
      robot.digital(3, 0);        // DO3 off
      break;
    case BLINK_ON:
      robot.digital(3, 1);        // DO3 on
      break;
  }
}

// Check the arrows out of the current state. Runs on every loop().
void runBlink() {
  unsigned long timeInState = millis() - blinkSince;  // ms in the current state
  switch (blinkState) {
    case BLINK_OFF:
      // OFF -> ON: SEQUENCE is in POT_SPEED and after 0.25 s
      if (sequenceState == SEQUENCE_POT_SPEED && timeInState >= 250) {
        enterBlink(BLINK_ON);
      }
      break;
    case BLINK_ON:
      // ON -> OFF: after 0.25 s
      if (timeInState >= 250) {
        enterBlink(BLINK_OFF);
      }
      break;
  }
}

// ========== Machine: COUNTER ==========
// Switch to a new state: restart its timer and run its one-time actions.
void enterCounter(CounterState next) {
  counterState = next;
  counterSince = millis();
  switch (next) {
    case COUNTER_WAIT_PRESS:
      Serial.println("COUNTER -> WAIT_PRESS");
      break;
    case COUNTER_PRESSED:
      Serial.println("COUNTER -> PRESSED");
      presses = presses + 1;
      Serial.print("presses: ");
      Serial.println(presses);
      break;
  }
}

// Check the arrows out of the current state. Runs on every loop().
void runCounter() {
  switch (counterState) {
    case COUNTER_WAIT_PRESS:
      // WAIT_PRESS -> PRESSED: switch 6 closed and armed is true
      if (button6 == 1 && armed == true) {
        enterCounter(COUNTER_PRESSED);
      }
      break;
    case COUNTER_PRESSED:
      // PRESSED -> WAIT_PRESS: switch 6 open
      if (button6 == 0) {
        enterCounter(COUNTER_WAIT_PRESS);
      }
      break;
  }
}

void setup() {
  Serial.begin(9600);
  attachInterrupt(digitalPinToInterrupt(2), encHandler, CHANGE);  // encoder channel A
  attachInterrupt(digitalPinToInterrupt(3), encHandler, CHANGE);  // encoder channel B
  robot.debounceInputs(10);           // a switch must hold steady 10 ms to count
  robot.competitionMode(true);        // outputs run only while the track is closed
  enterSequence(SEQUENCE_IDLE);       // SEQUENCE starts in IDLE
  enterBlink(BLINK_OFF);              // BLINK starts in OFF
  enterCounter(COUNTER_WAIT_PRESS);   // COUNTER starts in WAIT_PRESS
}

void loop() {
  // 1. Read every input once
  int newTrack = robot.trackCircuit();
  if (newTrack != track) trackChanged = millis();
  track = newTrack;
  int newButton4 = robot.readButton(4);
  if (newButton4 != button4) button4Changed = millis();
  button4 = newButton4;
  button6 = robot.readButton(6);
  pot = robot.readPOT();
  ultrasonic = smoothUltrasonic(robot.readUltrasonic());
  lidar = robot.readLIDAR();
  encoder = robot.encoderCount();

  // 2. Each machine checks its arrows
  runSequence();
  runBlink();
  runCounter();

  // 3. Set the outputs for each machine's current state
  outputsSequence();
  outputsBlink();
}
