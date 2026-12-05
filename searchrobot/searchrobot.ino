
#include "src/sensor/linesensor.h"
#include "src/sensor/ultrasonic.h"
#include "src/drive/drive.h"
#include "src/servo/servos.h"
#include "src/input/user_input.h"
#include "src/input/serial_input.h"
#include "src/navigation/navigation.h"
#include "src/utils/state.h"
#include "src/utils/debug.h"

void setup() { 
  Serial.begin(9600);
  Serial.println("Doing setup!");

  linesensorInit();
  linesensorLoadCalibration();

  ultrasonicInit();
  driveInit();
  servosInit();

  userInputInit();

  Serial.println("Done with setup!");
  serialInputPrintHelp();
}

void doMainRoutine(MODE inputState){
  switch (inputState)
  {
  case MODE::CALIBRATING:
    linesensorCalibrate();
    driveStop();
    break;
  case MODE::IDLE:
    driveStop();
    break;
  case MODE::NAVIGATING:
  {
    STATE currentStateCopy = stateGetState();  

    // Obstacle within ULTRASONIC_STOP_DISTANCE_MILLI_METER: stop and pause
    // navigation until it is further away than ULTRASONIC_RELEASE_DISTANCE_MILLI_METER.
    // Not while grabbing: the object being grabbed is that close on purpose.
    static bool stoppedForObstacle = false;
    if (ultrasonicIsObstacleClose() && currentStateCopy != STATE::GRABBING){
      if (!stoppedForObstacle) Serial.println(F("Obstacle close, stopping"));
      stoppedForObstacle = true;
      driveStop();
      break;
    }
    if (stoppedForObstacle) Serial.println(F("Obstacle gone, continuing"));
    stoppedForObstacle = false;

    doLineSensorRoutine();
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
  unsigned long loopStartTimeInMicroSeconds = micros();
  userInputUpdateStatus();
  static MODE lastInputState = MODE::IDLE;
  MODE currentInputState = userInputGetState();
  if(currentInputState == MODE::NAVIGATING && lastInputState != currentInputState) navigationStart();
  if(currentInputState == MODE::CALIBRATING && lastInputState != MODE::CALIBRATING) linesensorStartCalibration();
  if(lastInputState == MODE::CALIBRATING && currentInputState != MODE::CALIBRATING) {
    Serial.println("Calibration done, paste into linesensor.cpp:");
    linesensorPrintCalibration();
    linesensorLoadCalibration(); // the sweep is only printed, driving uses the saved values
  }
  lastInputState = currentInputState;
  doUltrasonicRoutine();
  doSerialInputRoutine();
  doMainRoutine(currentInputState);

  
  if (DEBUG) {
    debugPrintTelemetry();
    debugReportLoopDuration(micros() - loopStartTimeInMicroSeconds);
  }
}

