
#include "src/sensor/linesensor.h"
#include "src/drive/drive.h"
#include "src/input/user_input.h"
#include "src/navigation/navigation.h"
#include "src/utils/state.h"

#define DEBUG false
#define PRINT_INTERVAL_MILLI_SECONDS 50

static long currentTime = 0;
static long lastTime = 0;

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
    Serial.print(odometry.leftMotorDistanceCountMilliMeter);
    Serial.print("   Right mm: ");
    Serial.print(odometry.rightMotorDistanceCountMilliMeter);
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

void doMainRoutine(STATE state){
  switch (state)
  {
  case STATE::CALIBRATING:
    linesensorCalibrate();
    break;
  
  default:
    break;
  }
}

void loop() {
  userInputUpdateStatus();
  STATE currentStateCopy = stateGetState();

  if (lastTime != 0){ //make first loop lastTime is staggered once.
    lastTime = currentTime;
  }
  currentTime = micros();

  long deltaTimeMicros = currentTime - lastTime;
  

  doLineSensorRoutine(currentStateCopy, deltaTimeMicros);

  doMainRoutine(currentStateCopy);

  doNavigationRoutine(currentStateCopy);
  
  doDriveRoutine(currentStateCopy);
  
  if (DEBUG) {
    printTelemetry();
  }
}

