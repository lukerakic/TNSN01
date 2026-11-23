#include "drive.h"
#include <Arduino.h>

#define COUNTS_PER_REV 960.0f
#define WHEEL_DIMATER_MM 65.0f
#define AXEL_LENGTH_MM 100.0f //placeholdervalue  
#define MINIMUM_UPDATE_INTERVAL_MICRO_SECONDS 5000
#define KP 1.0f
#define KD 0.0f
#define KI 0.0f

static unsigned long lastTimeWhenMeasuredDistanceInMicroSeconds = 0;
static volatile float lastleftDistanceCountMilliMeter = 0;
static volatile float lastrightDistanceCountMilliMeter = 0;
static volatile float leftDistanceCountMilliMeter = 0;
static volatile float rightDistanceCountMilliMeter = 0;

static float targetMotorSpeedLeftMilliMeterPerSecond = 0;
static float targetMotorSpeedRightMilliMeterPerSecond = 0;
static float actualMotorSpeedLeftMilliMeterPerSecond = 0;
static float actualMotorSpeedRightMilliMeterPerSecond = 0;

static float errorLeftSpeed = 0;
static float errorRightSpeed = 0;
static float accumulatedErrorLeftSpeed = 0;
static float accumulatedErrorRightSpeed = 0;
static float lastErrorLeftSpeed = 0;
static float lastErrorRightSpeed = 0;

static int16_t controlSignalLeft = 0;
static int16_t controlSignalRight = 0;

void leftISR()  { leftDistanceCountMilliMeter  += actualMotorSpeedLeftMilliMeterPerSecond; }
void rightISR() { rightDistanceCountMilliMeter += actualMotorSpeedRightMilliMeterPerSecond; }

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

Odometry driveGetOdometry() {
  noInterrupts();
  float leftDistanceCountMilliMeterCopy = leftDistanceCountMilliMeter;
  float rightDistanceCountMilliMeterCopy = rightDistanceCountMilliMeter;  
  interrupts();
  
  float leftMotorDistanceCountMilliMeter =  leftDistanceCountMilliMeterCopy / COUNTS_PER_REV * PI * WHEEL_DIMATER_MM;
  float rightMotorDistanceCountMilliMeter =  rightDistanceCountMilliMeterCopy / COUNTS_PER_REV * PI * WHEEL_DIMATER_MM;
  
  Odometry odometry = {leftMotorDistanceCountMilliMeter, rightMotorDistanceCountMilliMeter};

  return odometry;
}

float driveGetAverageOdemetry(){
  return (leftDistanceCountMilliMeter + rightDistanceCountMilliMeter) / 2;
}

Speed driveGetMotorSpeed() {
  
  Speed speed = {targetMotorSpeedLeftMilliMeterPerSecond, targetMotorSpeedRightMilliMeterPerSecond, actualMotorSpeedLeftMilliMeterPerSecond, actualMotorSpeedRightMilliMeterPerSecond};
  
  return speed;
}

MotorSignal driveGetMotorSignal(){
  MotorSignal motorSignal = { errorLeftSpeed, errorRightSpeed, accumulatedErrorLeftSpeed, accumulatedErrorRightSpeed, lastErrorLeftSpeed, lastErrorRightSpeed, controlSignalLeft, controlSignalRight};
  return motorSignal;
}

void driveSetTargetMotorSpeed(long targetMotorSpeedLeft, long targetMotorSpeedRight){
  targetMotorSpeedLeftMilliMeterPerSecond = targetMotorSpeedLeft;
  targetMotorSpeedRightMilliMeterPerSecond = targetMotorSpeedRight;
}

void doStoppedRoutine(STATE state){
  targetMotorSpeedLeftMilliMeterPerSecond = 0;
  targetMotorSpeedRightMilliMeterPerSecond = 0; 
}

void driveUpdateActualMotorSpeed(long deltaTimeInMicroSeconds){
  float leftDistanceDiffrenceInMilliMeters = leftDistanceCountMilliMeter - lastleftDistanceCountMilliMeter;
  float rightDistanceDiffrenceInMilliMeters = rightDistanceCountMilliMeter - lastrightDistanceCountMilliMeter;
  lastleftDistanceCountMilliMeter = leftDistanceCountMilliMeter;
  lastrightDistanceCountMilliMeter = rightDistanceCountMilliMeter;

  actualMotorSpeedLeftMilliMeterPerSecond = leftDistanceDiffrenceInMilliMeters / (deltaTimeInMicroSeconds / 1000000.0f);
  actualMotorSpeedRightMilliMeterPerSecond = rightDistanceDiffrenceInMilliMeters / (deltaTimeInMicroSeconds / 1000000.0f);
}

void writeToLeftMotor(uint8_t valueLeftGoForward, uint8_t valueLeftGoBackward){
  analogWrite(OUTPUT_PIN_LEFT_GO_FORWARD,valueLeftGoForward);
  analogWrite(OUTPUT_PIN_LEFT_GO_BACKWARD,valueLeftGoBackward);
}

void writeToRightMotor(uint8_t valueRightGoForward, uint8_t valueRightGoBackward){
  analogWrite(OUTPUT_PIN_RIGHT_GO_FORWARD,valueRightGoForward);
  analogWrite(OUTPUT_PIN_RIGHT_GO_BACKWARD,valueRightGoBackward);
}

void motorReset(){
  writeToLeftMotor(0,0);
  writeToRightMotor(0,0);
}

void doDefaultRoutine(STATE state){
  //TODO: make so that steeringValue is uint8_t and how this is translated to left/right speed is more sophisticated, so that one wheel always stays at max speed, and diff over 255 goes to negative on the other wheel. Maybe even that one wheel switches direction to compensate.
  unsigned long currentTimeInMicroSeconds = micros();
  unsigned long deltaTimeInMicroSeconds = currentTimeInMicroSeconds - lastTimeWhenMeasuredDistanceInMicroSeconds;
  if ( deltaTimeInMicroSeconds >= MINIMUM_UPDATE_INTERVAL_MICRO_SECONDS){
    lastTimeWhenMeasuredDistanceInMicroSeconds = currentTimeInMicroSeconds; 
    driveUpdateActualMotorSpeed(deltaTimeInMicroSeconds);

    errorLeftSpeed = targetMotorSpeedLeftMilliMeterPerSecond - actualMotorSpeedLeftMilliMeterPerSecond;
    errorRightSpeed = targetMotorSpeedRightMilliMeterPerSecond - actualMotorSpeedRightMilliMeterPerSecond;

    accumulatedErrorLeftSpeed += errorLeftSpeed * deltaTimeInMicroSeconds;
    accumulatedErrorRightSpeed += errorRightSpeed * deltaTimeInMicroSeconds;

    float derivativeErrorLeftSpeed = (errorLeftSpeed - lastErrorLeftSpeed) / deltaTimeInMicroSeconds;
    float derivativeErrorRightSpeed = (errorRightSpeed - lastErrorRightSpeed) / deltaTimeInMicroSeconds;
    lastErrorLeftSpeed = errorLeftSpeed;
    lastErrorRightSpeed = errorRightSpeed;

    controlSignalLeft = constrain(KP * errorLeftSpeed + KI * accumulatedErrorLeftSpeed + KD * derivativeErrorLeftSpeed,-255, 255);
    controlSignalRight = constrain(KP * errorRightSpeed + KI * accumulatedErrorRightSpeed + KD * derivativeErrorRightSpeed,-255, 255);

    //WRITE NEW:
    if (controlSignalLeft > 0 ) {
      writeToLeftMotor(controlSignalLeft,0);
    } else {
      writeToLeftMotor(0,-controlSignalLeft);
    }

    if (controlSignalRight > 0) {
      writeToRightMotor(controlSignalRight, 0);
    } else {
      writeToRightMotor(0,-controlSignalRight);
    }
  }
}

void doDriveRoutine(STATE state) {
  switch (state)
  {
  case STATE::READY:
  case STATE::CALIBRATING:
  case STATE::STOPPED:
  case STATE::UNKNOWN:
    doStoppedRoutine(state);
    break;
  
  default:
    doDefaultRoutine(state);
    break;
  }
}

