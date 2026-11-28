#pragma once
#include "../utils/state.h"
#include <Arduino.h>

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

void doLineSensorRoutine(STATE state, long deltaTime);

LINE_FEATURE linesensorConsumeLineFeature();

uint16_t linesensorGetPosition();

float linesensorGetError();

float linesensorGetControlSignal();

bool linesensorIsDetectingLine();

void linesensorSetFeatureDetectionStateToWatching();

void linesensorSetFeatureDetectionStateToOff();

LINE_SENSOR_FEATURE_DETECTION_STATE linesensorGetFeatureDetectionState();
 
