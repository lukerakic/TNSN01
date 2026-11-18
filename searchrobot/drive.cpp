#include "drive.h"

unsigned long lastChangeTime = 0;
volatile long leftCount = 0;
volatile long rightCount = 0;
volatile int8_t dirSignLeft = 1;            // +1 forward, -1 backward
volatile int8_t dirSignRight = 1;
volatile int8_t motorSpeedLeft = 0;
volatile int8_t motorSpeedRight = 0;

void leftISR()  { leftCount  += dirSignLeft; }
void rightISR() { rightCount += dirSignRight; }

float getDistanceMm(volatile long &count) {
  noInterrupts();
  long c = count;      // copy safely while interrupts are off
  interrupts();
  return c / countsPerRev * PI * wheelDiameterMm;
}

void setMotorSpeeds(int8_t newMotorSpeedLeft, int8_t newMotorSpeedRight, int8_t newDirSignLeft, int8_t newDirSignRight) {
  dirSignLeft = newDirSignLeft;
  dirSignRight = newDirSignRight;
  motorSpeedLeft = newMotorSpeedLeft;
  motorSpeedRight = newMotorSpeedRight;
  
  analogWrite(output_right_go_forward,0)
  analogWrite(output_right_go_backward,0)
  analogWrite(output_left_go_backward,0)
  analogWrite(output_left_go_forward,0)

  if ( newDirSignRight > 0 )
    analogWrite(output_right_go_forward,motorSpeedRight);
  else
    analogWrite(output_right_go_backward,motorSpeedRight);

  if ( newDirSignLeft > 0 )
    analogWrite(output_left_go_forward,motorSpeedLeft)
  else
    analogWrite(output_left_go_backward,motorSpeedRight)
}

void readIfShouldUpdateMotorSpeeds(void){
  bool is_forward = (digitalRead(forward_pin) == LOW);
  bool is_backward = (digitalRead(backward_pin) == LOW);

  Direction newDir;
  if (is_forward && !is_backward) newDir = FORWARD;
  else if (is_backward && !is_forward) newDir = BACKWARD;
  else newDir = STOPPED;

  if (newDir != candidateDir) {
    candidateDir = newDir;
    lastChangeTime = millis();
  }
  if (candidateDir != currentDir && millis() - lastChangeTime >= debounceMs) {
    setDirection(candidateDir);
    currentDir = candidateDir;
  }
}

void 