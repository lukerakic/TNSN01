#include "linesensor.h"
#include <QTRSensors.h>

static QTRSensors qtr;
static uint16_t linesensor_output_raw[6];
static float position;
static float error;
static float last_error;

const float Kd;
const float Kp;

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


float linesensor_read_control_signal(void){
  position = (float) qtr.readLineBlack(linesensor_output_raw);
  error = position - 2500.0f; //2500 är om linjen är i mitten, se https://pololu.github.io/qtr-sensors-arduino/class_q_t_r_sensors.html#a8f2a5239ae547928284c5f81cd7ec89c

  float control_signal = Kp * error + Kd * (error - lastError);
  lastError = error;
  
  return control_signal;
}
