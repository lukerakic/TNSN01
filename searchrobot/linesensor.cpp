#include "linesensor.h"
void read_line_sensor(uint16_t* line_sensor_output){
  int i;
  for(i = 0; i < 6; i++){
    line_sensor_output[i] = analogRead(A0 + i);;
  }
}