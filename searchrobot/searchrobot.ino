
#include "src/sensor/linesensor.h"
#include "src/drive/"
#include "src/input/"
#include "src/navigation/navigation.h"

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
    Serial.print("   INPUT_STATE: ");
    Serial.print(userInputStateName(userInputGetStatus()));
    Serial.print("   NAVIGATION_STATE: ");
    Serial.print(navigationStateName(navigationGetState()));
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

void loop() {
  userInputSetStatus();
  linesensorUpdate();

  switch (userInputGetStatus())
  {
  case INPUT_STATE::CALIBRATING:
    driveSetBaseSpeed(0);
    driveSetSteering(0);
    linesensorCalibrate();
    break;

  case INPUT_STATE::NAVIGATING:
    driveSetBaseSpeed(MAX_MOTOR_SPEED);
    navigationUpdate();
    break;

  case INPUT_STATE::STOPPED:
    navigationReset();
    driveSetBaseSpeed(0);
    break;
  
  default:
    navigationReset();
    driveSetBaseSpeed(0);
    break;
  }

  driveUpdate();
  
  if (DEBUG) {
    printTelemetry();
  }
}

