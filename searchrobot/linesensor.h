#ifndef LINESENSOR_H
#define LINESENSOR_H
 
#include <Arduino.h>


void linesensorInit(void);
 

void linesensorCalibrate(void);

void linesensorUpdate(void);

uint16_t linesensorGetPosition(void);

float linesensorGetError(void);
 
#endif
 