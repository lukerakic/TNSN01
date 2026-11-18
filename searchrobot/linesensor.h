#pragma once
#include <Arduino.h>

void  linesensor_init(void);
void  linesensor_calibrate(unsigned int iters); 
float linesensor_read_control_signal(void); 
