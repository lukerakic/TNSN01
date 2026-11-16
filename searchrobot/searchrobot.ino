
#include "linesensor.h"

#define forward_pin 12
#define backward_pin 8
#define right_forward 6
#define right_backward 9
#define left_forward 10
#define left_backward 11

#define left_enc_a 2      // interrupt-capable on Leonardo
#define right_enc_a 7     // interrupt-capable on Leonardo

const int motorSpeed = 200;             // 0-255
const unsigned long debounceMs = 30;
const float countsPerRev = 960.0;       // verify by turning the wheel one full turn by hand
const float wheelDiameterMm = 65.0;     // change to your wheel

enum Direction { STOPPED, FORWARD, BACKWARD };
Direction currentDir = STOPPED;
Direction candidateDir = STOPPED;
unsigned long lastChangeTime = 0;

volatile long leftCount = 0;
volatile long rightCount = 0;
volatile int8_t dirSign = 1;            // +1 forward, -1 backward

void leftISR()  { leftCount  += dirSign; }
void rightISR() { rightCount += dirSign; }

void setup() {
  Serial.begin(9600);
  Serial.println("Doing setup!");

  linesensor_init();
  linesensor_calibrate(250);

  pinMode(forward_pin, INPUT_PULLUP);
  pinMode(backward_pin, INPUT_PULLUP);
  pinMode(right_forward, OUTPUT);
  pinMode(left_forward, OUTPUT);
  pinMode(right_backward, OUTPUT);
  pinMode(left_backward, OUTPUT);

  pinMode(left_enc_a, INPUT_PULLUP);
  pinMode(right_enc_a, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(left_enc_a), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(right_enc_a), rightISR, RISING);

  setDirection(STOPPED);
  Serial.println("Done with setup!");
}

void loop() {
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

  // Print distances twice a second
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print("Left mm: ");
    Serial.print(getDistanceMm(leftCount));
    Serial.print("   Right mm: ");
    Serial.print(getDistanceMm(rightCount));
    float angle = linesensor_read_angle();
    Serial.print("  Angle degree: ");
    Serial.println(angle);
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