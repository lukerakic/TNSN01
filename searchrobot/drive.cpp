#include "drive.h"

unsigned long lastChangeTime = 0;
volatile long leftCount = 0;
volatile long rightCount = 0;
volatile int8_t dirSignLeft = 1;            // +1 forward, -1 backward
volatile int8_t dirSignRight = 1;
uint8_t motorSpeedLeft = 0;
uint8_t motorSpeedRight = 0;
uint8_t baseMotorSpeed = 0;
int8_t motorSteeringAdjustmentValue = 0;

void leftISR()  { leftCount  += dirSignLeft; }
void rightISR() { rightCount += dirSignRight; }

odometry_t driveGetOdometry(void) {
  noInterrupts();
  long leftCountCopy = leftCount;      // copy safely while interrupts are off
  long rightCountCopy = rightCount;  
  interrupts();
  
  float leftMotorDistanceCountMilliMeter =  leftCountCopy / COUNTS_PER_REV * PI * WHEEL_DIMATER_MM;
  float rightMotorDistanceCountMilliMeter =  rightCountCopy / COUNTS_PER_REV * PI * WHEEL_DIMATER_MM;
  
  odometry_t odometry = {leftMotorDistanceCountMilliMeter, rightMotorDistanceCountMilliMeter};

  return odometry;
}

speed_t driveGetMotorSpeed(void) {
  
  speed_t speed = {motorSpeedLeft, motorSpeedRight, baseMotorSpeed, motorSteeringAdjustmentValue};

  return speed;
}

void driveUpdate(void) {
  motorSpeedLeft = constrain(baseMotorSpeed - motorSteeringAdjustmentValue, 0, 255); //maybe flip signs here depending on real-world test (how the light sensors and drive are connected)
  motorSpeedRight = constrain(baseMotorSpeed + motorSteeringAdjustmentValue, 0, 255);
  
  analogWrite(OUTPUT_PIN_RIGHT_GO_FORWARD,0);
  analogWrite(OUTPUT_PIN_RIGHT_GO_BACKWARD,0);
  analogWrite(OUTPUT_PIN_LEFT_GO_FORWARD,0);
  analogWrite(OUTPUT_PIN_LEFT_GO_BACKWARD,0);
  
  if ( dirSignRight > 0 ) {
    analogWrite(OUTPUT_PIN_RIGHT_GO_FORWARD,motorSpeedRight);
  } else {
    analogWrite(OUTPUT_PIN_RIGHT_GO_BACKWARD,motorSpeedRight);
  }
  
  if ( dirSignLeft > 0 ) {
    analogWrite(OUTPUT_PIN_LEFT_GO_FORWARD,motorSpeedLeft);
  } else {
    analogWrite(OUTPUT_PIN_LEFT_GO_BACKWARD,motorSpeedLeft);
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

void driveSetSteering(int8_t controlSignalToMotorSpeedAdjustment){
  motorSteeringAdjustmentValue = controlSignalToMotorSpeedAdjustment;
}

void driveSetBaseSpeed(uint8_t speed){
  baseMotorSpeed = speed;
}