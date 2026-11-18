#include "drive.h"

unsigned long lastChangeTime = 0;
volatile long leftCount = 0;
volatile long rightCount = 0;
volatile int8_t dirSignLeft = 1;            // +1 forward, -1 backward
volatile int8_t dirSignRight = 1;
volatile uint8_t motorSpeedLeft = 0;
volatile uint8_t motorSpeedRight = 0;

void leftISR()  { leftCount  += dirSignLeft; }
void rightISR() { rightCount += dirSignRight; }

odometry_t driveGetOdometry(void) {
  noInterrupts();
  long leftCountCopy = leftCount;      // copy safely while interrupts are off
  long rightCountCopy = rightCount;  
  interrupts();
  
  float leftMotorDistanceCountMilliMeter =  leftCountCopy / countsPerRev * PI * wheelDiameterMm;
  float rightMotorDistanceCountMilliMeter =  rightCountCopy / countsPerRev * PI * wheelDiameterMm;
  
  odometry_t odometry = {leftMotorDistanceCountMilliMeter, rightMotorDistanceCountMilliMeter};

  return odometry;
}


void setMotorSpeeds(uint8_t newMotorSpeedLeft, uint8_t newMotorSpeedRight, int8_t newDirSignLeft = dirSignLeft, int8_t newDirSignRight = dirSignRight) {
  dirSignLeft = newDirSignLeft;
  dirSignRight = newDirSignRight;
  motorSpeedLeft = newMotorSpeedLeft;
  motorSpeedRight = newMotorSpeedRight;
  
  analogWrite(OUTPUT_PIN_RIGHT_GO_FORWARD,0);
  analogWrite(OUTPUT_PIN_RIGHT_GO_BACKWARD,0);
  analogWrite(OUTPUT_PIN_LEFT_GO_FORWARD,0);
  analogWrite(OUTPUT_PIN_LEFT_GO_BACKWARD,0);
  
  if ( newDirSignRight > 0 ) {
    analogWrite(OUTPUT_PIN_RIGHT_GO_FORWARD,motorSpeedRight);
  } else {
    analogWrite(OUTPUT_PIN_RIGHT_GO_BACKWARD,motorSpeedRight);
  }
  
  if ( newDirSignLeft > 0 ) {
    analogWrite(OUTPUT_PIN_LEFT_GO_FORWARD,motorSpeedLeft);
  } else {
    analogWrite(OUTPUT_PIN_LEFT_GO_BACKWARD,motorSpeedRight);
  }
}

void driveInit(void){ 
  pinMode(OUTPUT_PIN_RIGHT_GO_FORWARD, OUTPUT);
  pinMode(OUTPUT_PIN_RIGHT_GO_BACKWARD, OUTPUT);
  pinMode(OUTPUT_PIN_LEFT_GO_FORWARD, OUTPUT);
  pinMode(OUTPUT_PIN_LEFT_GO_BACKWARD, OUTPUT);
  
  pinMode(INPUT_PIN_LEFT_IS_DRIVING, INPUT_PULLUP);
  pinMode(INPUT_PIN_RIGHT_IS_DRIVING, INPUT_PULLUP);
  
  attachInterrupt(digitalPinToInterrupt(INPUT_PIN_LEFT_IS_DRIVING), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(INPUT_PIN_RIGHT_IS_DRIVING), rightISR, RISING);
}

void driveUpdateMotorSpeed(uint8_t controlSignalToMotorSpeedAdjustment){
  uint8_t newMotorSpeedLeft = motorSpeedLeft + controlSignalToMotorSpeedAdjustment; //maybe flip signs here depending on real-world test (how the light sensors and drive are connected)
  uint8_t newMotorSpeedRight = motorSpeedRight - controlSignalToMotorSpeedAdjustment;

  setMotorSpeeds(newMotorSpeedLeft, newMotorSpeedRight);
}