#include "linesensor.h"

void setup() {
  Serial.begin(9600);
  linesensor_init();
  linesensor_calibrate(250);
}

void loop() {
  float angle;
  angle = linesensor_read_angle();
  printf("%f", angle);
}
