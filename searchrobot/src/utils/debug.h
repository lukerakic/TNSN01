#pragma once
#include <Arduino.h>

#define DEBUG_TELEMETRY true
#define DEBUG_MESSAGES true

#define TELEMETRY_PROFILE_DRIVE 0
#define TELEMETRY_PROFILE_LINE 1
#define TELEMETRY_PROFILE_NAVIGATION 2
#define TELEMETRY_PROFILE TELEMETRY_PROFILE_DRIVE

#define TELEMETRY_PRINT_INTERVAL_MILLI_SECONDS 500

inline void debugPrintAll() {}

template <typename T, typename... Rest>
inline void debugPrintAll(const T &first, const Rest &...rest)
{
  Serial.print(first);
  debugPrintAll(rest...);
}

#define DEBUG_PRINT(...)          \
  do                              \
  {                               \
    if (DEBUG_MESSAGES)           \
      debugPrintAll(__VA_ARGS__); \
  } while (0)
#define DEBUG_PRINTLN(...)        \
  do                              \
  {                               \
    if (DEBUG_MESSAGES)           \
    {                             \
      debugPrintAll(__VA_ARGS__); \
      Serial.println();           \
    }                             \
  } while (0)

void debugPrintTelemetry();

void debugReportLoopDuration(unsigned long loopDurationInMicroSeconds);

void debugReportRowLag(float rowLagInMilliMeters);
