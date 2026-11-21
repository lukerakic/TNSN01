#include "linesensor.h"
#include <QTRSensors.h>

static const uint8_t SENSOR_COUNT = 6;
static const float CENTER_POSITION = (SENSOR_COUNT - 1) * 1000.0f / 2.0f;

static QTRSensors qtr;
static uint16_t sensorValues[SENSOR_COUNT];
static uint16_t position = 0;

void linesensorInit(void) {
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A5, A4, A3, A2, A1, A0}, SENSOR_COUNT);
}

void linesensorCalibrate(void) {
  qtr.calibrate();
}

void linesensorUpdate(void) {
  position = qtr.readLineBlack(sensorValues);
}

uint16_t linesensorGetPosition(void) {
  return position;
}

float linesensorGetError(void) {
  return ((float)position - CENTER_POSITION) / CENTER_POSITION;
}

