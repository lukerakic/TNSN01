
#include "linesensor.h"
#include "drive.h"
#include "user_input.h"
#include "navigation.h"

static unsigned long currentTime = 0;
static unsigned long lastPrint = 0;
static bool wasDriving = false;

const bool DEBUG = true;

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
  odometry_t odometry = driveGetOdometry();
  speed_t speed = driveGetMotorSpeed();

  Serial.print("Time ms: ");
  Serial.print(currentTime);
  Serial.print("   driveToggle: ");
  Serial.print(driveToggle);
  Serial.print("   calibrateToggle: ");
  Serial.print(calibrateToggle);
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

  if (driveToggle) {
    if (!wasDriving) navigationReset();
    driveSetBaseSpeed(MAX_MOTOR_SPEED);
    navigationUpdate();
  } else if (calibrateToggle) {
    driveSetBaseSpeed(0);
    driveSetSteering(0);
    linesensorCalibrate();
  } else {
    driveSetBaseSpeed(0);
    driveSetSteering(0);
  }
  wasDriving = driveToggle;

  driveUpdate();
  
  printTelemetry();
}

