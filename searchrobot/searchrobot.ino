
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
    doServosGrabAndLiftRoutine(); // TEMP: lets the 'grab' serial command run the sequence in IDLE
    break;
  case MODE::NAVIGATING:
  {
    STATE currentStateCopy = stateGetState();  

    // Safety net: obstacle within ULTRASONIC_STOP_DISTANCE_MILLI_METER while turning,
    // aligning etc. stops and pauses navigation until it is further away than
    // ULTRASONIC_RELEASE_DISTANCE_MILLI_METER. While following, navigation approaches
    // and grabs the object instead (see APPROACHING in navigation.cpp).
    bool stateHandlesObject =
      currentStateCopy == STATE::FOLLOWING ||
      currentStateCopy == STATE::APPROACHING ||
      currentStateCopy == STATE::GRABBING;
    static bool stoppedForObstacle = false;
    if (ultrasonicIsObstacleClose() && !stateHandlesObject){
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

