#include "drive.h"
#include <Arduino.h>

#define COUNTS_PER_REV 960.0f
#define WHEEL_DIMATER_MM 65.0f
#define MINIMUM_UPDATE_INTERVAL_MICRO_SECONDS 10000
#define KP 1.0f
#define KD 0.0f
#define KI 0.0f
#define FEED_FORWARD_K 0.655f //measured 2026-11-30
#define FEED_FORWARD_DEAD_BAND 12.0f //measured 2026-11-30
#define SPEED_LOW_PASS_FILTER_K 1.0f

static unsigned long lastTimeWhenMeasuredDistanceInMicroSeconds = 0;

static long lastLeftEncoderTicks = 0;
static long lastRightEncoderTicks = 0;
static volatile long leftEncoderTicks = 0;
static volatile long rightEncoderTicks = 0;
static volatile int8_t leftDirectionSign = 1;
static volatile int8_t rightDirectionSign = 1;

static float targetMotorSpeedLeftMilliMeterPerSecond = 0;
static float targetMotorSpeedRightMilliMeterPerSecond = 0;
static float actualMotorSpeedLeftMilliMeterPerSecond = 0;
static float actualMotorSpeedRightMilliMeterPerSecond = 0;

static float errorLeftSpeed = 0;
static float errorRightSpeed = 0;
static float accumulatedErrorLeftSpeed = 0;
static float accumulatedErrorRightSpeed = 0;
static bool antiWhindUpLeftOn = false;
static bool antiWhindUpRightOn = false;

static float lastErrorLeftSpeed = 0;
static float lastErrorRightSpeed = 0;

static int16_t controlSignalLeft = 0;
static int16_t controlSignalRight = 0;

#define ENCODER_MIN_TICK_INTERVAL_US 150

void leftISR(){
  static unsigned long lastUs = 0;
  unsigned long now = micros();
  if (now - lastUs < ENCODER_MIN_TICK_INTERVAL_US) return;
  lastUs = now;
  leftEncoderTicks += leftDirectionSign;
}

void rightISR(){
  static unsigned long lastUs = 0;
  unsigned long now = micros();
  if (now - lastUs < ENCODER_MIN_TICK_INTERVAL_US) return;
  lastUs = now;
  rightEncoderTicks += rightDirectionSign;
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

float convertTickToMilliMeter(long tick){
  return tick / COUNTS_PER_REV * PI * WHEEL_DIMATER_MM;
}

Odometry driveGetOdometry() {
  noInterrupts();
  long leftEncoderTicksCopy = leftEncoderTicks;
  long rightEncoderTicksCopy = rightEncoderTicks;  
  interrupts();
  
  float leftMotorDistanceMilliMeter = convertTickToMilliMeter(leftEncoderTicksCopy);
  float rightMotorDistanceMilliMeter =  convertTickToMilliMeter(rightEncoderTicksCopy);
  
  Odometry odometry = {leftMotorDistanceMilliMeter, rightMotorDistanceMilliMeter};

  return odometry;
}

EncoderTicks driveGetEncoderTicks() {
  noInterrupts();
  long leftEncoderTicksCopy = leftEncoderTicks;
  long rightEncoderTicksCopy = rightEncoderTicks;
  interrupts();

  EncoderTicks encoderTicks = {leftEncoderTicksCopy, rightEncoderTicksCopy};

  return encoderTicks;
}

float driveGetAverageOdemetry(){
  noInterrupts();
  long leftEncoderTicksCopy = leftEncoderTicks;
  long rightEncoderTicksCopy = rightEncoderTicks;  
  interrupts();

  return (convertTickToMilliMeter(leftEncoderTicksCopy) + convertTickToMilliMeter(rightEncoderTicksCopy)) / 2;
}

Speed driveGetMotorSpeed() {
  
  Speed speed = {targetMotorSpeedLeftMilliMeterPerSecond, targetMotorSpeedRightMilliMeterPerSecond, actualMotorSpeedLeftMilliMeterPerSecond, actualMotorSpeedRightMilliMeterPerSecond};
  
  return speed;
}

MotorSignal driveGetMotorSignal(){
  MotorSignal motorSignal = { errorLeftSpeed, errorRightSpeed, accumulatedErrorLeftSpeed, accumulatedErrorRightSpeed, lastErrorLeftSpeed, lastErrorRightSpeed, controlSignalLeft, controlSignalRight};
  return motorSignal;
}

void driveSetTargetMotorSpeed(float targetMotorSpeedLeft, float targetMotorSpeedRight){
  if (targetMotorSpeedLeft == 0 || targetMotorSpeedLeft * targetMotorSpeedLeftMilliMeterPerSecond < 0){
    accumulatedErrorLeftSpeed = 0;
  }
  if (targetMotorSpeedRight == 0 || targetMotorSpeedRight * targetMotorSpeedRightMilliMeterPerSecond < 0){
    accumulatedErrorRightSpeed = 0;
  }

  targetMotorSpeedLeftMilliMeterPerSecond = targetMotorSpeedLeft;
  targetMotorSpeedRightMilliMeterPerSecond = targetMotorSpeedRight;
}

void driveUpdateActualMotorSpeed(long deltaTimeInMicroSeconds){
  noInterrupts();
  long leftEncoderTicksCopy = leftEncoderTicks;
  long rightEncoderTicksCopy = rightEncoderTicks;  
  interrupts();
  
  long leftTickDiffrence = leftEncoderTicksCopy - lastLeftEncoderTicks;
  long rightTickDiffrence = rightEncoderTicksCopy - lastRightEncoderTicks;
  lastLeftEncoderTicks = leftEncoderTicksCopy;
  lastRightEncoderTicks = rightEncoderTicksCopy;
  
  float newLeftSpeed = convertTickToMilliMeter(leftTickDiffrence) / (deltaTimeInMicroSeconds / 1000000.0f);
  float newRightSpeed = convertTickToMilliMeter(rightTickDiffrence) / (deltaTimeInMicroSeconds / 1000000.0f);
  
  actualMotorSpeedLeftMilliMeterPerSecond = actualMotorSpeedLeftMilliMeterPerSecond + SPEED_LOW_PASS_FILTER_K * (newLeftSpeed - actualMotorSpeedLeftMilliMeterPerSecond);
  actualMotorSpeedRightMilliMeterPerSecond = actualMotorSpeedRightMilliMeterPerSecond + SPEED_LOW_PASS_FILTER_K * (newRightSpeed - actualMotorSpeedRightMilliMeterPerSecond);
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

void driveStop(){
  driveSetTargetMotorSpeed(0,0);
  motorReset();
  lastTimeWhenMeasuredDistanceInMicroSeconds = micros();
  EncoderTicks ticks = driveGetEncoderTicks();
  lastLeftEncoderTicks = ticks.leftEncoderTicks;
  lastRightEncoderTicks = ticks.rightEncoderTicks;
  actualMotorSpeedLeftMilliMeterPerSecond = 0;
  actualMotorSpeedRightMilliMeterPerSecond = 0;
  lastErrorLeftSpeed = 0;
  lastErrorRightSpeed = 0;
}

static float feedforwardControlSignal(float targetSpeed){
  if (targetSpeed == 0) return 0;
  float dir = targetSpeed > 0 ? 1 : -1;
  return dir * (FEED_FORWARD_DEAD_BAND + FEED_FORWARD_K * fabs(targetSpeed));
}

void doDefaultRoutine(){ 
  unsigned long currentTimeInMicroSeconds = micros();
  unsigned long deltaTimeInMicroSeconds = currentTimeInMicroSeconds - lastTimeWhenMeasuredDistanceInMicroSeconds;
  if ( deltaTimeInMicroSeconds >= MINIMUM_UPDATE_INTERVAL_MICRO_SECONDS){
    lastTimeWhenMeasuredDistanceInMicroSeconds = currentTimeInMicroSeconds; 
    driveUpdateActualMotorSpeed(deltaTimeInMicroSeconds);

    errorLeftSpeed = targetMotorSpeedLeftMilliMeterPerSecond - actualMotorSpeedLeftMilliMeterPerSecond;
    errorRightSpeed = targetMotorSpeedRightMilliMeterPerSecond - actualMotorSpeedRightMilliMeterPerSecond;

    if (!antiWhindUpLeftOn){
      accumulatedErrorLeftSpeed += errorLeftSpeed * deltaTimeInMicroSeconds / 1000000.0f;
    } 
    if (!antiWhindUpRightOn){
      accumulatedErrorRightSpeed += errorRightSpeed * deltaTimeInMicroSeconds / 1000000.0f;
    }

    float derivativeErrorLeftSpeed = (errorLeftSpeed - lastErrorLeftSpeed) / (deltaTimeInMicroSeconds / 1000000.0f);
    float derivativeErrorRightSpeed = (errorRightSpeed - lastErrorRightSpeed) / (deltaTimeInMicroSeconds / 1000000.0f);
    lastErrorLeftSpeed = errorLeftSpeed;
    lastErrorRightSpeed = errorRightSpeed;

    float nonClampedControlSignalLeft = feedforwardControlSignal(targetMotorSpeedLeftMilliMeterPerSecond) + KP * errorLeftSpeed + KI * accumulatedErrorLeftSpeed + KD * derivativeErrorLeftSpeed;
    float nonClampedControlSignalRight = feedforwardControlSignal(targetMotorSpeedRightMilliMeterPerSecond) + KP * errorRightSpeed + KI * accumulatedErrorRightSpeed + KD * derivativeErrorRightSpeed;

    controlSignalLeft = constrain(nonClampedControlSignalLeft,-255.0f,255.0f);
    controlSignalRight = constrain(nonClampedControlSignalRight,-255.0f,255.0f);

    bool leftShouldBeZero = 
      targetMotorSpeedLeftMilliMeterPerSecond == 0 || 
      (targetMotorSpeedLeftMilliMeterPerSecond * controlSignalLeft < 0);
    
    bool rightShouldBeZero = 
      targetMotorSpeedRightMilliMeterPerSecond == 0 || 
      (targetMotorSpeedRightMilliMeterPerSecond * controlSignalRight < 0);

    if (leftShouldBeZero){
      controlSignalLeft = 0;
    }
    if (rightShouldBeZero){
      controlSignalRight = 0;
    }

    antiWhindUpLeftOn = fabs(nonClampedControlSignalLeft) > 255.0f || leftShouldBeZero;
    antiWhindUpRightOn = fabs(nonClampedControlSignalRight) > 255.0f || rightShouldBeZero;

    //WRITE NEW:
    if (controlSignalLeft > 0 ) {
      leftDirectionSign = 1;
      writeToLeftMotor(controlSignalLeft,0);
    } else if (controlSignalLeft < 0 ) {
      leftDirectionSign = -1;
      writeToLeftMotor(0,-controlSignalLeft);
    } else {
      writeToLeftMotor(0,0);
    }

    if (controlSignalRight > 0) {
      rightDirectionSign = 1;
      writeToRightMotor(controlSignalRight, 0);
    } else if (controlSignalRight < 0) {
      rightDirectionSign = -1;
      writeToRightMotor(0,-controlSignalRight);
    } else {
      writeToRightMotor(0,0);
    }
  }
}

void doDriveRoutine(STATE state) {
  switch (state)
  {
  case STATE::STOPPED:
  case STATE::GRABBING:
  case STATE::EXITING: //placeholder: holds still until exiting is implemented
  case STATE::UNKNOWN:
    driveStop();
    break;
  
  default:
    doDefaultRoutine();
    break;
  }
}

