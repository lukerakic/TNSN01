#ifndef LINESENSOR_H
#define LINESENSOR_H
 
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

void linesensorInit();

void linesensorCalibrate();

void linesensorUpdate();

uint16_t linesensorGetPosition();

float linesensorGetError();
 
#endif
 