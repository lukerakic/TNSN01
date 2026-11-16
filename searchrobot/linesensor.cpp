#include "linesensor.h"
#include <QTRSensors.h>

static QTRSensors qtr;
static uint16_t linesensor_output_raw[6];

void  linesensor_init(void){
  //printf(qtr.getType());
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A5, A4, A3, A2, A1, A0}, 6);
}


void  linesensor_calibrate(unsigned int iters){
  for (uint8_t i = 0; i < iters; i++)
  {
    qtr.calibrate();
    delay(20);
  }
}


float linesensor_read_angle(void){
  float position = (float) qtr.readLineBlack(linesensor_output_raw);
  float error = position - 2500.0f; //2500 är om linjen är i mitten, se https://pololu.github.io/qtr-sensors-arduino/class_q_t_r_sensors.html#a8f2a5239ae547928284c5f81cd7ec89c

  float norm     = constrain(error / 2500.0f, -1.0f, 1.0f);
  
  return norm * LINESENSOR_MAX_STEER_DEG;
}
