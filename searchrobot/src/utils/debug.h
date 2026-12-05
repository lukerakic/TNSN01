#pragma once
#include <Arduino.h>

#define DEBUG true

#define TELEMETRY_PROFILE_DRIVE 0
#define TELEMETRY_PROFILE_LINE 1
#define TELEMETRY_PROFILE_NAVIGATION 2
#define TELEMETRY_PROFILE TELEMETRY_PROFILE_DRIVE

#define TELEMETRY_PRINT_INTERVAL_MILLI_SECONDS 500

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

void debugPrintTelemetry();

void debugReportLoopDuration(unsigned long loopDurationInMicroSeconds);

void debugReportRowLag(float rowLagInMilliMeters);
