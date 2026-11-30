
#include "src/sensor/linesensor.h"
#include "src/drive/drive.h"
#include "src/input/user_input.h"
#include "src/navigation/navigation.h"
#include "src/utils/state.h"
#include "src/utils/debug.h"

void setup() {
  Serial.begin(9600);
  Serial.println("Doing setup!");

  linesensorInit();

  driveInit();

  userInputInit();

  Serial.println("Done with setup!");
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
  if(lastInputState == MODE::CALIBRATING && currentInputState != MODE::CALIBRATING) linesensorPrintCalibration();
  lastInputState = currentInputState;
  doMainRoutine(currentInputState);

  
  if (DEBUG) {
    debugPrintTelemetry();
    debugReportLoopDuration(micros() - loopStartTimeInMicroSeconds);
  }
}

