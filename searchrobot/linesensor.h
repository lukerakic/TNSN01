#ifndef LINESENSOR_H
#define LINESENSOR_H
 
#include <Arduino.h>


void linesensorInit();

void linesensorCalibrate();

void linesensorUpdate();

uint16_t linesensorGetPosition();

float linesensorGetError();
 
#endif
 