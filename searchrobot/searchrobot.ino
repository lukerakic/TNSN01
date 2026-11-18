#define forward_pin 12
#define backward_pin 8
#define right_forward 6
#define right_backward 9
#define left_forward 10
#define left_backward 11

#define drive_button_pin 5

#define left_enc_a 3      // interrupt-capable on Leonardo
#define right_enc_a 7     // interrupt-capable on Leonardo

const int motorSpeed = 200;             // 0-255
const unsigned long debounceMs = 30;
const float countsPerRev = 960.0;       // verify by turning the wheel one full turn by hand
const float wheelDiameterMm = 68.0;     // change to your wheel

// --- driveDistance tuning ---
const float Kp = 0.3;                          // PWM change per count of difference between wheels
const int maxCorrection = 40;                  // limit on how much PWM is shifted between wheels
const unsigned long controlIntervalMs = 20;    // how often the correction is recalculated

enum Direction { STOPPED, FORWARD, BACKWARD };
Direction currentDir = STOPPED;
Direction candidateDir = STOPPED;
unsigned long lastChangeTime = 0;

volatile long leftCount = 0;
volatile long rightCount = 0;
volatile int8_t dirSign = 1;            // +1 forward, -1 backward

void leftISR()  { leftCount  += dirSign; }
void rightISR() { rightCount += dirSign; }

bool driveDistance(float distanceMm, int speed, bool forward = true, unsigned long timeoutMs = 15000);

void setup() {
  Serial.begin(9600);

  pinMode(forward_pin, INPUT_PULLUP);
  pinMode(backward_pin, INPUT_PULLUP);
  pinMode(drive_button_pin, INPUT_PULLUP);   // button to GND, LOW = pressed
  
  pinMode(right_forward, OUTPUT);
  pinMode(left_forward, OUTPUT);
  pinMode(right_backward, OUTPUT);
  pinMode(left_backward, OUTPUT);

  pinMode(left_enc_a, INPUT_PULLUP);
  pinMode(right_enc_a, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(left_enc_a), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(right_enc_a), rightISR, RISING);

  setDirection(STOPPED);
}

void loop() {
    // Drive-distance button on pin 5
  if (digitalRead(drive_button_pin) == LOW) {
    delay(30);                                    // debounce
    if (digitalRead(drive_button_pin) == LOW) {
      delay(500);                                 // time to take your finger away
      driveDistance(500, 180);                    // 500 mm forward at PWM 180
      while (digitalRead(drive_button_pin) == LOW) {}   // wait for release so it doesn't repeat
      delay(30);
      return;                                     // restart loop() fresh
    }
  }

  bool forward = (digitalRead(forward_pin) == LOW);
  bool backward = (digitalRead(backward_pin) == LOW);

  Direction newDir;
  if (forward && !backward) newDir = FORWARD;
  else if (backward && !forward) newDir = BACKWARD;
  else newDir = STOPPED;

  if (newDir != candidateDir) {
    candidateDir = newDir;
    lastChangeTime = millis();
  }
  if (candidateDir != currentDir && millis() - lastChangeTime >= debounceMs) {
    setDirection(candidateDir);
    currentDir = candidateDir;
  }

  // Print the left count whenever it changes (max 20 times per second)
  static long lastPrintedCount = 0;
  static unsigned long lastPrintTime = 0;

  noInterrupts();
  long c = leftCount;     // copy safely while interrupts are off
  interrupts();

  if (c != lastPrintedCount && millis() - lastPrintTime >= 50) {
    Serial.print("Left count: ");
    Serial.println(c);
    lastPrintedCount = c;
    lastPrintTime = millis();
  }
}

float getDistanceMm(volatile long &count) {
  noInterrupts();
  long c = count;      // copy safely while interrupts are off
  interrupts();
  return c / countsPerRev * PI * wheelDiameterMm;
}

void setDirection(Direction dir) {
  if (dir == FORWARD) dirSign = 1;       // set before motors move
  if (dir == BACKWARD) dirSign = -1;     // STOPPED keeps the last sign

  analogWrite(right_forward, 0);
  analogWrite(left_forward, 0);
  analogWrite(right_backward, 0);
  analogWrite(left_backward, 0);

  if (dir == FORWARD) {
    analogWrite(right_forward, motorSpeed);
    analogWrite(left_forward, motorSpeed);
  } else if (dir == BACKWARD) {
    analogWrite(right_backward, motorSpeed);
    analogWrite(left_backward, motorSpeed);
  }
}

// ---------------------------------------------------------------
// Drive a set distance with left/right correction
// ---------------------------------------------------------------

long getCount(volatile long &count) {
  noInterrupts();
  long c = count;
  interrupts();
  return c;
}

void setMotors(int leftPWM, int rightPWM, bool forward) {
  leftPWM = constrain(leftPWM, 0, 255);
  rightPWM = constrain(rightPWM, 0, 255);

  if (forward) {
    analogWrite(left_backward, 0);     // opposite direction off first
    analogWrite(right_backward, 0);
    analogWrite(left_forward, leftPWM);
    analogWrite(right_forward, rightPWM);
  } else {
    analogWrite(left_forward, 0);
    analogWrite(right_forward, 0);
    analogWrite(left_backward, leftPWM);
    analogWrite(right_backward, rightPWM);
  }
}

// Drives both wheels distanceMm at a base PWM speed (0-255), correcting so they stay in sync.
// Returns true if the distance was reached, false if it timed out.
bool driveDistance(float distanceMm, int speed, bool forward, unsigned long timeoutMs) {
  long targetCounts = (long)(distanceMm / (PI * wheelDiameterMm) * countsPerRev);

  long startLeft = getCount(leftCount);
  long startRight = getCount(rightCount);

  dirSign = forward ? 1 : -1;              // set before the motors move
  setMotors(speed, speed, forward);

  unsigned long startTime = millis();
  unsigned long lastControl = startTime;
  bool reached = false;

  while (millis() - startTime < timeoutMs) {
    long left = abs(getCount(leftCount) - startLeft);
    long right = abs(getCount(rightCount) - startRight);

    if ((left + right) / 2 >= targetCounts) {
      reached = true;
      break;
    }

    if (millis() - lastControl >= controlIntervalMs) {
      lastControl = millis();

      long error = left - right;           // positive = left wheel is ahead
      int correction = constrain((int)(Kp * error), -maxCorrection, maxCorrection);

      // Slow the wheel that's ahead, speed up the one that's behind
      setMotors(speed - correction, speed + correction, forward);
    }
  }

  setMotors(0, 0, forward);                // stop
  currentDir = STOPPED;                    // keep the button logic in sync
  candidateDir = STOPPED;

  Serial.print("Done. Left counts: ");
  Serial.print(abs(getCount(leftCount) - startLeft));
  Serial.print("  Right counts: ");
  Serial.println(abs(getCount(rightCount) - startRight));

  return reached;
}
