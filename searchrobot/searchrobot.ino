
#include "linesensor.h"
#include "drive.h"
#include "user_input.h"
#include "navigation.h"

const unsigned long debounceMs = 30;

void setup() {
  Serial.begin(9600);
  Serial.println("Doing setup!");

  linesensorInit();
  linesensorCalibrate(250);

  driveInit();

  userInputInit();

  Serial.println("Done with setup!");
}

void loop() {
  
  userInputPoll();
  navigationUpdate();

  // Print distances twice a second
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    odometry_t odometry = driveGetOdometry();
    float linesensorControlSignal = linesensorReadControlSignal();
    Serial.print("Left mm: ");
    Serial.print(odometry.leftMotorDistanceCountMilliMeter);
    Serial.print("   Right mm: ");
    Serial.print(odometry.rightMotorDistanceCountMilliMeter);
    Serial.print("   lineSensorControlSignal: ");
    Serial.println(linesensorControlSignal);
  }
}

