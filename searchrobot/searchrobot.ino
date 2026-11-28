
#include "src/sensor/linesensor.h"
#include "src/drive/drive.h"
#include "src/input/user_input.h"
#include "src/navigation/navigation.h"
#include "src/utils/state.h"

#define DEBUG false
#define PRINT_INTERVAL_MILLI_SECONDS 50

template <typename T>
void debugSerialPrint(const T &value){
  if (DEBUG) {
    Serial.print(value);
  }
}

template <typename T>
void debugSerialPrintLn(const T &value){
  if (DEBUG) {
    Serial.println(value);
  }
}

void printTelemetry(void) {
  static unsigned long currentTimePrint = 0;
  static unsigned long lastPrint = 0;

  currentTimePrint = millis();

  if (currentTimePrint - lastPrint >= PRINT_INTERVAL_MILLI_SECONDS) {
    lastPrint = currentTimePrint;
    Odometry odometry = driveGetOdometry();
    Speed speed = driveGetMotorSpeed();

    Serial.print("Time ms: ");
    Serial.print(currentTimePrint);
    Serial.print("   STATE: ");
    Serial.print(stateToString(stateGetState()));
    Serial.print("   Left mm: ");
    Serial.print(odometry.leftMotorDistanceMilliMeter);
    Serial.print("   Right mm: ");
    Serial.print(odometry.rightMotorDistanceMilliMeter);
    Serial.print("   linePosition: ");
    Serial.print(linesensorGetPosition());
    Serial.print("   lineError: ");
    Serial.print(linesensorGetError(), 3);
    Serial.print("   targetMotorSpeedLeft: ");
    Serial.print(speed.targetMotorSpeedLeftMilliMeterPerSecond);
    Serial.print("   targetMotorSpeedRight: ");
    Serial.print(speed.targetMotorSpeedRightMilliMeterPerSecond);
    Serial.print("   actualMotorSpeedLeft: ");
    Serial.print(speed.actualMotorSpeedLeftMilliMeterPerSecond);
    Serial.print("   actualMotorSpeedRight: ");
    Serial.println(speed.actualMotorSpeedRightMilliMeterPerSecond);
  }
}

void setup() {
  Serial.begin(9600);
  Serial.println("Doing setup!");

  linesensorInit();

  driveInit();

  userInputInit();

  Serial.println("Done with setup!");
}

void doMainRoutine(INPUT_STATE inputState){
  switch (inputState)
  {
  case INPUT_STATE::CALIBRATING:
    linesensorCalibrate();
    driveStop();
    break;
  case INPUT_STATE::IDLE:
    driveStop();
    break;
  case INPUT_STATE::NAVIGATING:
  {
    STATE currentStateCopy = stateGetState();  
    doLineSensorRoutine(currentStateCopy);
    doNavigationRoutine(currentStateCopy);
    doDriveRoutine(currentStateCopy);
  }
    break;
  
  default:
    driveStop();
    break;
  }
}

void loop() {
  userInputUpdateStatus();
  static INPUT_STATE lastInputState = INPUT_STATE::IDLE;
  INPUT_STATE currentInputState = userInputGetState();
  if(currentInputState == INPUT_STATE::NAVIGATING && lastInputState != currentInputState) navigationStart();
  lastInputState = currentInputState;
  doMainRoutine(currentInputState);

  
  if (DEBUG) {
    printTelemetry();
  }
}

