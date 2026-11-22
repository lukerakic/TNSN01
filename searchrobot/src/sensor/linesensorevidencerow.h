#pragma once
#include <Arduino.h>

#define SENSORS_PER_ROW 6
#define DARK_ABOVE 600;
#define LIGHT_BELOW 400;

class LineSensorEvidenceRow {
public:
  bool isDark(uint8_t position) const {
    return bits & (1 << position);
  }

  void setDark(uint8_t position) {
    bits |= (1 << position);
  }

  uint8_t raw() const {
    return bits;
  }

  static LineSensorEvidenceRow fromSensorValues(const uint16_t values[], const LineSensorEvidenceRow &previous) {
    LineSensorEvidenceRow row;
    for (uint8_t i = 0; i < SENSORS_PER_ROW; i++) {
      uint8_t position = SENSORS_PER_ROW - 1 - i;
      bool dark;
      if (previous.isDark(position)) {
        dark = values[i] >= LIGHT_BELOW;
      } else {
        dark = values[i] > DARK_ABOVE;
      }
      if (dark) {
        row.setDark(position);
      }
    }
    return row;
  }

  void print(Print &out) const {
    for (uint8_t position = 0; position < SENSORS_PER_ROW; position++) {
      out.print(isDark(position) ? '#' : '.');
    }
  }

private:
  uint8_t bits = 0;
};