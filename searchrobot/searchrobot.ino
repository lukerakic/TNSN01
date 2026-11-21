
#include "linesensor.h"
#include "drive.h"
#include "user_input.h"
#include "navigation.h"

static unsigned long currentTime = 0;
static unsigned long lastPrint = 0;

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
  driveUpdate();

  if (driveToggle) {
    driveSetBaseSpeed(MAX_MOTOR_SPEED);
    navigationUpdate();
  } else if (calibrateToggle) {
    linesensorCalibrate(250);
  } else {
    driveSetBaseSpeed(0);
    driveSetSteering(0);
  }
  // Print distances twice a second
  if (DEBUG) {
    currentTime = millis();
    debugSerialPrint("Time ms: ");
    debugSerialPrint(currentTime);
    debugSerialPrint("   driveToggle: ");
    debugSerialPrint(driveToggle);
    debugSerialPrint("   calibrateToggle: ");
    debugSerialPrint(calibrateToggle);

    odometry_t odometry = driveGetOdometry();
    debugSerialPrint("   Left mm: ");
    debugSerialPrint(odometry.leftMotorDistanceCountMilliMeter);
    debugSerialPrint("   Right mm: ");
    debugSerialPrint(odometry.rightMotorDistanceCountMilliMeter);

    float linesensorControlSignal = linesensorReadControlSignal();
    debugSerialPrint("   lineSensorControlSignal: ");
    debugSerialPrint(linesensorControlSignal);

    speed_t speed = driveGetMotorSpeed();
    debugSerialPrint("   motorSpeedLeft: ");
    debugSerialPrint(speed.motorSpeedLeft);
    debugSerialPrint("   motorSpeedRight: ");
    debugSerialPrint(speed.motorSpeedRight);
    debugSerialPrint("   baseMotorSpeed: ");
    debugSerialPrint(speed.baseMotorSpeed);
    debugSerialPrint("   motorSteeringAdjustmentValue: ");
    debugSerialPrintLn(speed.motorSteeringAdjustmentValue);
  }
}

