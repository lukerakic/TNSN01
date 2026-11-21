#include "drive.h"

const float COUNTS_PER_REV = 960.0f;
const float WHEEL_DIMATER_MM = 65.0f;

unsigned long lastChangeTime = 0;
volatile long leftCount = 0;
volatile long rightCount = 0;
volatile int8_t dirSignLeft = 1;
volatile int8_t dirSignRight = 1;
uint8_t motorSpeedLeft = 0;
uint8_t motorSpeedRight = 0;
uint8_t baseMotorSpeed = 0;
int8_t motorSteeringAdjustmentValue = 0;

void leftISR()  { leftCount  += dirSignLeft; }
void rightISR() { rightCount += dirSignRight; }

odometry_t driveGetOdometry() {
  noInterrupts();
  long leftCountCopy = leftCount;
  long rightCountCopy = rightCount;  
  interrupts();
  
  float leftMotorDistanceCountMilliMeter =  leftCountCopy / COUNTS_PER_REV * PI * WHEEL_DIMATER_MM;
  float rightMotorDistanceCountMilliMeter =  rightCountCopy / COUNTS_PER_REV * PI * WHEEL_DIMATER_MM;
  
  odometry_t odometry = {leftMotorDistanceCountMilliMeter, rightMotorDistanceCountMilliMeter};

  return odometry;
}

speed_t driveGetMotorSpeed() {
  
  speed_t speed = {motorSpeedLeft, motorSpeedRight, baseMotorSpeed, motorSteeringAdjustmentValue};

  return speed;
}

void driveUpdate() {
  //TODO: make so that steeringValue is uint8_t and how this is translated to left/right speed is more sophisticated, so that one wheel always stays at max speed, and diff over 255 goes to negative on the other wheel. Maybe even that one wheel switches direction to compensate.
  motorSpeedLeft = constrain(baseMotorSpeed - motorSteeringAdjustmentValue, 0, 255);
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

void driveInit(){ 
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