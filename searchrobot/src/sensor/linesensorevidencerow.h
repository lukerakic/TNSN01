#pragma once
#include <Arduino.h>

#define SENSORS_PER_ROW 6
#define DARK_ABOVE 850 //600
#define LIGHT_BELOW 750 //400

class LineSensorBufferRow {
public:
  bool isDark(uint8_t position) const {
    return bits & (1 << position);
  }

  void setDark(uint8_t position) {
    bits |= (1 << position);
  }

  bool leftIsDark() const {
    return isDark(5);
  }

  bool rightIsDark() const {
    return isDark(0);
  }

  bool centerIsDark() const {
    return isDark(3) || isDark(2);
  }

  bool anyIsDark() const {
    return isDark(5) || isDark(4) || isDark(3) || isDark(2) || isDark(1) || isDark(0);
  }

  bool allIsLight() const {
    return !isDark(5) && !isDark(4) && !isDark(3) && !isDark(2) && !isDark(1) && !isDark(0);
  }

  uint8_t raw() const {
    return bits;
  }

  static LineSensorBufferRow fromSensorValues(const uint16_t values[], const LineSensorBufferRow &previous) {
    LineSensorBufferRow row;
    for (uint8_t bit_index = 0; bit_index < SENSORS_PER_ROW; bit_index++) {
      bool dark;
      if (previous.isDark(bit_index)) {
        dark = values[bit_index] >= LIGHT_BELOW;
      } else {
        dark = values[bit_index] > DARK_ABOVE;
      }
      if (dark) {
        row.setDark(bit_index);
      }
    }
    return row;
  }

  void print(Print &out) const {
    for (int8_t bit_index = SENSORS_PER_ROW - 1; bit_index >= 0; bit_index--) {
      out.print(isDark(bit_index) ? '#' : '.');
    }
  }

private:
  uint8_t bits = 0; //left (high index) bits mean left on the light array, and right (low index) bits mean right on the light array
};