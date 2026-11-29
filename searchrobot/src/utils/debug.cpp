#include "debug.h"
#include "state.h"
#include "../drive/drive.h"
#include "../sensor/linesensor.h"
#include "../input/user_input.h"

static unsigned long longestLoopDurationInMicroSeconds = 0;

void debugReportLoopDuration(unsigned long loopDurationInMicroSeconds){
  if (loopDurationInMicroSeconds > longestLoopDurationInMicroSeconds){
    longestLoopDurationInMicroSeconds = loopDurationInMicroSeconds;
  }
}

static void debugPrintCommonTelemetry(unsigned long currentTimeInMilliSeconds){
  Serial.print(F("t:"));
  Serial.print(currentTimeInMilliSeconds);
  Serial.print(F(",loopMaxUs:"));
  Serial.print(longestLoopDurationInMicroSeconds);
  longestLoopDurationInMicroSeconds = 0;
  Serial.print(F(",mode:"));
  Serial.print((int) userInputGetState());
  Serial.print(F(",state:"));
  Serial.print(stateToString(stateGetState()));
}

static void debugPrintDriveTelemetry(){
  Odometry odometry = driveGetOdometry();
  Speed speed = driveGetMotorSpeed();
  MotorSignal motorSignal = driveGetMotorSignal();
  EncoderTicks encoderTicks = driveGetEncoderTicks();

  Serial.print(F(",tickL:"));
  Serial.print(encoderTicks.leftEncoderTicks);
  Serial.print(F(",tickR:"));
  Serial.print(encoderTicks.rightEncoderTicks);
  Serial.print(F(",distL:"));
  Serial.print(odometry.leftMotorDistanceMilliMeter);
  Serial.print(F(",distR:"));
  Serial.print(odometry.rightMotorDistanceMilliMeter);
  Serial.print(F(",tgtL:"));
  Serial.print(speed.targetMotorSpeedLeftMilliMeterPerSecond);
  Serial.print(F(",tgtR:"));
  Serial.print(speed.targetMotorSpeedRightMilliMeterPerSecond);
  Serial.print(F(",actL:"));
  Serial.print(speed.actualMotorSpeedLeftMilliMeterPerSecond);
  Serial.print(F(",actR:"));
  Serial.print(speed.actualMotorSpeedRightMilliMeterPerSecond);
  Serial.print(F(",pwmL:"));
  Serial.print(motorSignal.controlSignalLeft);
  Serial.print(F(",pwmR:"));
  Serial.print(motorSignal.controlSignalRight);
  Serial.print(F(",intL:"));
  Serial.print(motorSignal.accumulatedErrorLeftSpeed);
  Serial.print(F(",intR:"));
  Serial.print(motorSignal.accumulatedErrorRightSpeed);
}

static void debugPrintLineTelemetry(){
  Serial.print(F(",pos:"));
  Serial.print(linesensorGetPosition());
  Serial.print(F(",err:"));
  Serial.print(linesensorGetError(), 3);
}

static void debugPrintNavigationTelemetry(){
}

void debugPrintTelemetry(){
  static unsigned long lastPrintTimeInMilliSeconds = 0;
  unsigned long currentTimeInMilliSeconds = millis();

  if (currentTimeInMilliSeconds - lastPrintTimeInMilliSeconds < TELEMETRY_PRINT_INTERVAL_MILLI_SECONDS) return;
  lastPrintTimeInMilliSeconds = currentTimeInMilliSeconds;

  debugPrintCommonTelemetry(currentTimeInMilliSeconds);

  switch (TELEMETRY_PROFILE)
  {
  case TELEMETRY_PROFILE_DRIVE:
    debugPrintDriveTelemetry();
    break;

  case TELEMETRY_PROFILE_LINE:
    debugPrintLineTelemetry();
    break;

  case TELEMETRY_PROFILE_NAVIGATION:
    debugPrintNavigationTelemetry();
    break;

  default:
    break;
  }

  Serial.println();
}
