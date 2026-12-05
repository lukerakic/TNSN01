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

enum class DETECTOR_PHASE{
    OFF,
    WATCHING,
    RECORDING,
    CAPTURED,
};

void linesensorInit();

// Load the hardcoded calibration selected by TERRAIN in linesensor.cpp.
void linesensorLoadCalibration();

// Clear calibration before a new sweep.
void linesensorStartCalibration();

// Take calibration samples. Call repeatedly while sweeping.
void linesensorCalibrate();

// Print current min/max in a copy-paste format.
void linesensorPrintCalibration();

void doLineSensorRoutine();

LINE_FEATURE linesensorConsumeLineFeature();

const __FlashStringHelper* lineFeatureToString(LINE_FEATURE feature);

uint16_t linesensorGetPosition();

float linesensorGetError();

float linesensorGetControlSignal();

bool linesensorIsLineVisable();

bool linesensorCenterIsDark();

bool linesensorAnyIsDark();

void linesensorArmDetector();

void linesensorDisarmDetector();

DETECTOR_PHASE linesensorGetDetectorPhase();

void linesensorStart();
 
