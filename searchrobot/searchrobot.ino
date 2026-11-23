
#include "src/sensor/linesensor.h"
#include "src/drive/drive.h"
#include "src/input/user_input.h"
#include "src/navigation/navigation.h"
#include "src/utils/state.h"

const bool DEBUG = false;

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

static const unsigned long PRINT_INTERVAL_MS = 50;

void printTelemetry(void) {
  static unsigned long currentTime = 0;
  static unsigned long lastPrint = 0;

  currentTime = millis();

  if (currentTime - lastPrint >= 500) {
    lastPrint = currentTime;
    odometry_t odometry = driveGetOdometry();
    speed_t speed = driveGetMotorSpeed();

    Serial.print("Time ms: ");
    Serial.print(currentTime);
    Serial.print("   STATE: ");
    Serial.print(stateStateToString(stateGetState()));
    Serial.print("   Left mm: ");
    Serial.print(odometry.leftMotorDistanceCountMilliMeter);
    Serial.print("   Right mm: ");
    Serial.print(odometry.rightMotorDistanceCountMilliMeter);
    Serial.print("   position: ");
    Serial.print(linesensorGetPosition());
    Serial.print("   error: ");
    Serial.print(linesensorGetError(), 3);
    Serial.print("   motorSpeedLeft: ");
    Serial.print(speed.motorSpeedLeft);
    Serial.print("   motorSpeedRight: ");
    Serial.print(speed.motorSpeedRight);
    Serial.print("   baseMotorSpeed: ");
    Serial.print(speed.baseMotorSpeed);
    Serial.print("   steering: ");
    Serial.println(speed.motorSteeringAdjustmentValue);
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

void doStateRoutine(){
  STATE currentState = stateGetState();
  switch (currentState)
  {
  case STATE::CALIBRATING:
    driveSetBaseSpeed(0);
    driveSetSteering(0);
    linesensorCalibrate();
    break;
    
  case STATE::READY:
  case STATE::FOLLOWING:
  case STATE::RECOVERING:
  case STATE::EXAMING:
  case STATE::TURNING:
      doNavigationRoutine(currentState);
      break;

  case STATE::STOPPED:
    navigationReset();
    driveSetBaseSpeed(0);
    break;
  
  default:
    navigationReset();
    driveSetBaseSpeed(0);
    break;
  }
}

void loop() {
  userInputSetStatus();
  linesensorUpdate();

  doStateRoutine();
  
  driveUpdate();
  
  if (DEBUG) {
    printTelemetry();
  }
}

