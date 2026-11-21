#include "linesensor.h"
#include <QTRSensors.h>

static const uint8_t SENSOR_COUNT = 6;
static const float CENTER_POSITION = (SENSOR_COUNT - 1) * 1000.0f / 2.0f;

static QTRSensors qtr;
static uint16_t sensorValues[SENSOR_COUNT];
static uint16_t position = 0;

void linesensorInit() {
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A5, A4, A3, A2, A1, A0}, SENSOR_COUNT);
}

void linesensorCalibrate() {
  qtr.calibrate();
}

void linesensorUpdate() {
  position = qtr.readLineBlack(sensorValues);
}

uint16_t linesensorGetPosition() {
  return position;
}

float linesensorGetError() {
  return ((float)position - CENTER_POSITION) / CENTER_POSITION;
}
