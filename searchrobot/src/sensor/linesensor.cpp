#include "linesensor.h"
#include "ringbuffer.h"
#include "linesensorevidencerow.h"
#include <QTRSensors.h>

#define BUFFER_SIZE 64
#define DISTANCE_BETWEEN_SCANS_MM 1
#define SENSOR_COUNT 6
#define CENTER_POSITION ((SENSOR_COUNT - 1) * 1000.0f / 2.0f)

static QTRSensors qtr;
static uint16_t sensorValues[SENSOR_COUNT];
static uint16_t position = 0;
static RingBuffer<LineSensorEvidenceRow,64> buffer;

void linesensorInit() {
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A5, A4, A3, A2, A1, A0}, SENSOR_COUNT);
}

void linesensorCalibrate() {
  qtr.calibrate();
}

void linesensorUpdate() {
  position = qtr.readLineBlack(sensorValues);
  LineSensorEvidenceRow row = LineSensorEvidenceRow::fromSensorValues(sensorValues, buffer.getNewest());  
  buffer.push(row); 
  buffer.getNewest().print(Serial);
  Serial.println(" ");
}

uint16_t linesensorGetPosition() {
  return position;  
}

float linesensorGetError() {
  return ((float)position - CENTER_POSITION) / CENTER_POSITION;
}