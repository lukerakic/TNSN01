#pragma once
#include <Arduino.h>

void  linesensorInit(void);
void  linesensorCalibrate(unsigned int iters); 
float linesensorReadControlSignal(void); 
