// me2110 v1.1.0 bench test
// Open the Serial Monitor (any baud, "Newline" or "No line ending") and send
// one letter to start a test. Send x at any time to stop everything.
//
//   i  inputs        a  argument checks    d  debounce counts     u  ultrasonic
//   o  outputs       g  competition gate   r  debounce resync     l  LIDAR
//   e  encoder       f  gate fallback      t  timing report       x  stop
//
// Inside g and f: send 1 to command Motor 1 + DO1 on, 0 to command them off.
// Inside f: send p to toggle "call moveMotor() every pass".

#include <me2110.h>
me2110 robot(1);

void encHandler() { robot.doEncoder(); }
void dummyISR() { }

IntervalTimer t1, t2, t3, t4;   // used only by the fallback test

char mode = 'x';
unsigned long modeStart = 0;    // millis() when the current test began
unsigned long lastPrint = 0;
unsigned long setupAt = 0;      // millis() when setup() began
long passes = 0;
int lastStep = -1;
int lastCount = 0;              // encoder test

// edge counters for the debounce test
int lastRaw = 0, lastDeb = 0;
long rawEdges = 0, debEdges = 0;

// fallback test
bool everyPass = false;
int cmdOn = 0;

void allOff() {
  robot.moveMotor(1, 1, 0);
  robot.moveMotor(2, 1, 0);
  for (int p = 1; p <= 4; p++) robot.digital(p, 0);
}

void stopAll() {
  if (mode == 'f') { t1.end(); t2.end(); t3.end(); t4.end(); }
  if (mode == 'e') { detachInterrupt(digitalPinToInterrupt(2)); detachInterrupt(digitalPinToInterrupt(3)); }
  robot.competitionMode(false);
  robot.debounceInputs(0);
  allOff();
  mode = 'x';
  Serial.println("Stopped. Send a letter to start a test.");
}

void printMenu() {
  Serial.println();
  Serial.println("me2110 v1.1.0 bench test");
  Serial.println(" i inputs   o outputs   a arguments   g gate   f gate fallback");
  Serial.println(" d debounce   r resync   e encoder   u ultrasonic   l LIDAR   t timing   x stop");
}

void startMode(char m) {
  if (mode != 'x') stopAll();
  mode = m; modeStart = millis(); lastPrint = 0; passes = 0; lastStep = -1;
  switch (m) {
    case 'i': Serial.println("INPUTS: close each switch in turn. 5 lines per second."); break;
    case 'o': Serial.println("OUTPUTS: 2 s per step. Watch the motors, LEDs D23/D22 and DO1-DO4."); break;
    case 'a': Serial.println("ARGUMENTS: 3 s per check. Each line says what should happen."); break;
    case 'g':
      robot.competitionMode(true);
      cmdOn = 1;
      robot.moveMotor(1, 1, 150);   // commanded once, never again unless 1 or 0 is sent
      robot.digital(1, 1);
      Serial.println("GATE: Motor 1 + DO1 commanded ON once. Open and close the track.");
      break;
    case 'f': {
      int got = t1.begin(dummyISR, 1000) + t2.begin(dummyISR, 1000) + t3.begin(dummyISR, 1000) + t4.begin(dummyISR, 1000);
      Serial.print("FALLBACK: IntervalTimers taken by this sketch: "); Serial.println(got);
      robot.competitionMode(true);
      everyPass = false; cmdOn = 1;
      robot.moveMotor(1, 1, 150);
      robot.digital(1, 1);
      Serial.println("Motor 1 + DO1 commanded ON once. Send p to call moveMotor() every pass.");
      break;
    }
    case 'd':
      robot.debounceInputs(20);
      lastRaw = 0; lastDeb = 0; rawEdges = 0; debEdges = 0;
      Serial.println("DEBOUNCE: press switch 4 ten times. Raw edges vs 20 ms debounced presses.");
      break;
    case 'r':
      robot.debounceInputs(20);
      Serial.println("RESYNC: send r to read switch 5 once. Hold it closed, then send r.");
      break;
    case 'e':
      attachInterrupt(digitalPinToInterrupt(2), encHandler, CHANGE);
      attachInterrupt(digitalPinToInterrupt(3), encHandler, CHANGE);
      Serial.println("ENCODER: turn the encoder shaft by hand. Prints when the count changes, up to 5 times per second.");
      lastCount = robot.encoderCount();
      break;
    case 'u': Serial.println("ULTRASONIC: distance, read time and loop rate, 5 lines per second."); break;
    case 'l': Serial.println("LIDAR: distance, read time and loop rate. The first read includes sensor start-up."); break;
    case 't':
      Serial.print("setup() began "); Serial.print(setupAt); Serial.println(" ms after power on.");
      mode = 'x';
      break;
    default: mode = 'x'; printMenu(); break;
  }
}

void setup() {
  setupAt = millis();
  Serial.begin(9600);
}

void loop() {
  // ----- commands from the Serial Monitor
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r' || c == ' ') continue;
    if ((mode == 'g' || mode == 'f') && (c == '1' || c == '0')) {
      cmdOn = (c == '1');
      robot.moveMotor(1, 1, cmdOn ? 150 : 0);
      robot.digital(1, cmdOn);
      Serial.println(cmdOn ? "Commanded ON" : "Commanded OFF");
    } else if (mode == 'f' && c == 'p') {
      everyPass = !everyPass;
      Serial.println(everyPass ? "moveMotor() now runs every pass" : "moveMotor() no longer runs every pass");
    } else if (mode == 'r' && c == 'r') {
      Serial.print("readButton(5) = "); Serial.println(robot.readButton(5));
    } else if (c == 'x') {
      stopAll();
    } else {
      startMode(c);
    }
  }

  unsigned long t = millis() - modeStart;
  bool tick = millis() - lastPrint >= 200;
  passes++;

  switch (mode) {
    case 'i':
      if (tick) {
        lastPrint = millis();
        Serial.print("track "); Serial.print(robot.trackCircuit());
        Serial.print(" | sw 2:"); Serial.print(robot.readButton(2));
        Serial.print(" 3:"); Serial.print(robot.readButton(3));
        Serial.print(" 4:"); Serial.print(robot.readButton(4));
        Serial.print(" 5:"); Serial.print(robot.readButton(5));
        Serial.print(" 6:"); Serial.print(robot.readButton(6));
        Serial.print(" 7:"); Serial.print(robot.readButton(7));
        Serial.print(" 8:"); Serial.print(robot.readButton(8));
        Serial.print(" 9:"); Serial.print(robot.readButton(9));
        Serial.print(" | pot "); Serial.println(robot.readPOT());
      }
      break;

    case 'o': {
      int step = t / 2000;
      if (step != lastStep) {
        lastStep = step;
        allOff();
        const char *say[] = { "M1 forward 150: D23 solid", "M1 reverse 150: D23 blinks", "M1 stop",
                              "M2 forward 150: D22 solid", "M2 reverse 150: D22 blinks", "M2 stop",
                              "DO1 on", "DO2 on", "DO3 on", "DO4 on", "Done" };
        if (step <= 10) { Serial.print("Step "); Serial.print(step + 1); Serial.print(": "); Serial.println(say[step]); }
      }
      if (step == 0) robot.moveMotor(1, 1, 150);
      else if (step == 1) robot.moveMotor(1, 2, 150);   // every pass, so the LED blinks
      else if (step == 3) robot.moveMotor(2, 1, 150);
      else if (step == 4) robot.moveMotor(2, 2, 150);
      else if (step >= 6 && step <= 9) robot.digital(step - 5, 1);
      else if (step > 10) stopAll();
      break;
    }

    case 'a': {
      int step = t / 3000;
      if (step != lastStep) {
        lastStep = step;
        allOff();
        switch (step) {
          case 0: robot.digital(5, 1);         Serial.println("digital(5, 1): no output turns on"); break;
          case 1: robot.digital(0, 1);         Serial.println("digital(0, 1): no output turns on"); break;
          case 2: robot.digital(1, 255);       Serial.println("digital(1, 255): DO1 stays off"); break;
          case 3: robot.moveMotor(3, 1, 200);  Serial.println("moveMotor(3, 1, 200): no motor runs"); break;
          case 4: robot.moveMotor(1, 0, 200);  Serial.println("moveMotor(1, 0, 200): M1 stays stopped"); break;
          case 5: robot.moveMotor(1, 1, 300);  Serial.println("moveMotor(1, 1, 300): M1 full speed, same as 255"); break;
          case 6: robot.moveMotor(1, 1, 255);  Serial.println("moveMotor(1, 1, 255): compare with the step before"); break;
          case 7: robot.moveMotor(1, 1, -50);  Serial.println("moveMotor(1, 1, -50): M1 stopped"); break;
          default: stopAll(); break;
        }
      }
      break;
    }

    case 'g':
      if (tick) {
        lastPrint = millis();
        Serial.print("track "); Serial.print(robot.trackCircuit());
        Serial.print(" | commanded "); Serial.println(cmdOn ? "ON" : "OFF");
      }
      break;

    case 'f':
      if (everyPass) { robot.moveMotor(1, 1, cmdOn ? 150 : 0); robot.digital(1, cmdOn); }
      if (tick) {
        lastPrint = millis();
        Serial.print("track pin "); Serial.print(!digitalRead(37));   // raw read: trackCircuit() would service the gate
        Serial.print(" | every pass "); Serial.println(everyPass ? "yes" : "no");
      }
      break;

    case 'd': {
      int raw = !digitalRead(27);          // the raw pin behind readButton(4)
      int deb = robot.readButton(4);       // 20 ms debounced
      if (raw && !lastRaw) rawEdges++;
      if (deb && !lastDeb) {
        debEdges++;
        Serial.print("press "); Serial.print(debEdges);
        Serial.print(" | raw edges so far "); Serial.println(rawEdges);
      }
      lastRaw = raw; lastDeb = deb;
      break;
    }

    case 'e': {
      int c = robot.encoderCount();
      if (c != lastCount && tick) {         // print changes, at most every 200 ms
        lastCount = c; lastPrint = millis();
        Serial.print("count "); Serial.print(c);
        Serial.print(" | dir "); Serial.print(robot.encoderDir());
        Serial.print(" | A "); Serial.print(digitalRead(2));
        Serial.print(" B "); Serial.println(digitalRead(3));
      }
      break;
    }

    case 'u':
    case 'l': {
      unsigned long a = micros();
      int d = (mode == 'u') ? robot.readUltrasonic() : robot.readLIDAR();
      unsigned long readUs = micros() - a;
      if (tick) {
        float rate = passes * 1000.0 / (millis() - lastPrint + 1);
        lastPrint = millis(); passes = 0;
        Serial.print(mode == 'u' ? "cm " : "mm "); Serial.print(d);
        Serial.print(" | read "); Serial.print(readUs / 1000.0, 1);
        Serial.print(" ms | loop "); Serial.print(rate, 0); Serial.println(" passes/s");
      }
      break;
    }

    default:
      break;
  }
}
