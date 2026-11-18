
#include "linesensor.h"
#include "drive.h"

const unsigned long debounceMs = 30;

void setup() {
  Serial.begin(9600);
  Serial.println("Doing setup!");

  linesensor_init();
  linesensor_calibrate(250);

  pinMode(input_forward, INPUT_PULLUP);
  pinMode(input_backward, INPUT_PULLUP);
  pinMode(output_right_forward, OUTPUT);
  pinMode(output_right_backward, OUTPUT);
  pinMode(output_left_forward, OUTPUT);
  pinMode(output_left_backward, OUTPUT);

  pinMode(left_enc_a, INPUT_PULLUP);
  pinMode(right_enc_a, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(left_enc_a), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(right_enc_a), rightISR, RISING);

  setDirection(STOPPED);
  Serial.println("Done with setup!");
}

void loop() {
  

  // Print distances twice a second
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint >= 500) {
    lastPrint = millis();
    Serial.print("Left mm: ");
    Serial.print(getDistanceMm(leftCount));
    Serial.print("   Right mm: ");
    Serial.print(getDistanceMm(rightCount));
    float control_signal = linesensor_read_control_signal();
    Serial.print("  linesensor_read_control_signal: ");
    Serial.println(control_signal);
  }
}

