#pragma once
#include "../utils/state.h"
#include <Arduino.h>

#define LINESENSOR_DISTANCE_BETWEEN_SCANS_MM 3

#define LINESENSOR_MINIMUM_CONSECUTIVE_MM 9
#define LINESENSOR_MINIMUM_CONSECUTIVE_ROWS ((LINESENSOR_MINIMUM_CONSECUTIVE_MM + LINESENSOR_DISTANCE_BETWEEN_SCANS_MM - 1)  / LINESENSOR_DISTANCE_BETWEEN_SCANS_MM)
static_assert(LINESENSOR_MINIMUM_CONSECUTIVE_ROWS >= 2);

#define LINESENSOR_TAPE_WIDTH_MM 25.0f
#define LINESENSOR_CAPTURE_DISTANCE_PAST_JUNCTION_CENTER_MM (LINESENSOR_TAPE_WIDTH_MM / 2.0f + LINESENSOR_MINIMUM_CONSECUTIVE_ROWS * LINESENSOR_DISTANCE_BETWEEN_SCANS_MM)


enum class LINE_FEATURE{
    LINE,
    LEFT_TURN,
    RIGHT_TURN,
    LEFT_T,
    RIGHT_T,
    STRAIGHT_T,
    CROSSING,
    LINE_END,
    MISSING,
    UNKNOWN,
};

enum class LINE_SENSOR_FEATURE_DETECTION_STATE{
    OFF,
    WATCHING,
    RECORDING,
    CAPTURED,
};

void linesensorInit();

void linesensorCalibrate();

void doLineSensorRoutine();

LINE_FEATURE linesensorConsumeLineFeature();

uint16_t linesensorGetPosition();

float linesensorGetError();

float linesensorGetControlSignal();

bool linesensorIsLineVisable();

void linesensorSetFeatureDetectionStateToWatching();

void linesensorSetFeatureDetectionStateToOff();

LINE_SENSOR_FEATURE_DETECTION_STATE linesensorGetFeatureDetectionState();

void linesensorStart();
 
