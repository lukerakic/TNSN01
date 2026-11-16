#include "linesensor.h"

void setup() {
  Serial.begin(9600);
}

void loop() {
  uint16_t line_sensor_output[6];
  read_line_sensor(line_sensor_output);
  int i;
  for(i = 0; i < 6; i++){
    Serial.print(line_sensor_output[i]);
    Serial.print(" ");
  }
  Serial.println("");
}
