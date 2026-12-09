
#include "src/sensor/linesensor.h"
#include "src/sensor/ultrasonic.h"
#include "src/drive/drive.h"
#include "src/servo/servos.h"
#include "src/input/user_input.h"
#include "src/input/serial_input.h"
#include "src/navigation/navigation.h"
#include "src/utils/state.h"
#include "src/utils/debug.h"

void setup()
{
  Serial.begin(9600);
  DEBUG_PRINTLN(F("Doing setup!"));

  linesensorInit();
  linesensorLoadCalibration();

  ultrasonicInit();
  driveInit();
  servosInit();

  userInputInit();

  DEBUG_PRINTLN(F("Done with setup!"));
  serialInputPrintHelp();
}

void doMainRoutine(MODE inputState)
{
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

void loop()
{
  unsigned long loopStartTimeInMicroSeconds = micros();
  userInputUpdateStatus();
  static MODE lastInputState = MODE::IDLE;
  MODE currentInputState = userInputGetState();
  if (currentInputState == MODE::NAVIGATING && lastInputState != currentInputState)
    navigationStart();
  if (currentInputState == MODE::CALIBRATING && lastInputState != MODE::CALIBRATING)
    linesensorStartCalibration();
  if (lastInputState == MODE::CALIBRATING && currentInputState != MODE::CALIBRATING)
  {
    DEBUG_PRINTLN(F("Calibration done, paste into linesensor.cpp:"));
    linesensorPrintCalibration();
    linesensorLoadCalibration(); // the sweep is only printed, driving uses the saved values
  }
  lastInputState = currentInputState;
  doUltrasonicRoutine();
  // doSerialInputRoutine();
  doMainRoutine(currentInputState);

  if (DEBUG_TELEMETRY)
  {
    debugPrintTelemetry();
    debugReportLoopDuration(micros() - loopStartTimeInMicroSeconds);
  }
}
