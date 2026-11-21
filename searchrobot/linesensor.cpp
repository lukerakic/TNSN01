#include "linesensor.h"
#include <QTRSensors.h>

static QTRSensors qtr;
static uint16_t linesensorOutputRaw[6];
static float position;
static float error;
static float lastError;

const float Kd = 1.0f;
const float Kp = 0.05f;

void  linesensorInit(void){
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A5, A4, A3, A2, A1, A0}, 6);
}


void  linesensorCalibrate(unsigned int iters){
  qtr.calibrate();
  /* for (uint8_t i = 0; i < iters; i++)
  {
    qtr.calibrate();
    Serial.print("Time ms: ");
    Serial.print(millis());
    Serial.print(" ");
    Serial.print(i);
    Serial.print(" out of ");
    Serial.println(iters);
  } */
}

float linesensorReadControlSignal(void){
  position = (float) qtr.readLineBlack(linesensorOutputRaw);
  /* Serial.print("position: ");
  Serial.println(position); */
  error = position - 2500.0f; //2500 är om linjen är i mitten, se https://pololu.github.io/qtr-sensors-arduino/class_q_t_r_sensors.html#a8f2a5239ae547928284c5f81cd7ec89c

  float controlSignal = Kp * error + Kd * (error - lastError);
  lastError = error;
  
  return controlSignal;
}
