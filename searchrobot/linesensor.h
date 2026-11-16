#pragma once
#include <Arduino.h>

#define LINESENSOR_MAX_STEER_DEG  30.0f

void  linesensor_init(void);
void  linesensor_calibrate(unsigned int iters); 
float linesensor_read_angle(void); 
