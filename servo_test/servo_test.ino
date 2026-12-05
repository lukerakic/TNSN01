// Servo test: type a value in Serial Monitor and press Enter.
//
//   90        -> servo 1 to 90 degrees
//   1500      -> servo 1 to a 1500 us pulse
//   2 45      -> servo 2 to 45 degrees
//   2 1200    -> servo 2 to a 1200 us pulse
//
// Values 0..180 are degrees. Values 700..2300 are the pulse width in microseconds.
// Wiring: orange -> signal pin, red -> 5V supply, brown -> GND (shared with Arduino).
#include <Servo.h>

#define SERVO_PIN_1 10
#define SERVO_PIN_2 9

// FS5106B: about 180 degrees of travel over 700..2300 us (Pololu product page).
// Passing these to attach() makes 0..180 degrees map onto this range, and the
// Servo library then clamps every pulse to it. Pulses outside it make the servo
// drive toward a position it can't reach, so it never stops.
#define SERVO_MIN_PULSE_MICRO_SECONDS 700
#define SERVO_MAX_PULSE_MICRO_SECONDS 2300

#define MIN_DEGREES 0
#define MAX_DEGREES 180   // the Servo library treats anything above 180 as 180

Servo claw;
Servo arm;

char line[24];
uint8_t lineLength = 0;

void setup() {
  Serial.begin(9600);
  // The Leonardo's USB serial needs a moment after reset. Wait up to 3 s
  // for Serial Monitor so the help text isn't lost, then run anyway.
  while (!Serial && millis() < 3000) {}

  claw.attach(SERVO_PIN_1, SERVO_MIN_PULSE_MICRO_SECONDS, SERVO_MAX_PULSE_MICRO_SECONDS);
  arm.attach(SERVO_PIN_2, SERVO_MIN_PULSE_MICRO_SECONDS, SERVO_MAX_PULSE_MICRO_SECONDS);

  claw.write(50);
  arm.write(160);
  Serial.println(F("Servo test. Both servos start at 90 degrees."));
  Serial.println(F("Type: <value> for servo 1, or <servo 1|2> <value>"));
  Serial.println(F("Value 0..180 = degrees, 700..2300 = pulse in us"));
}

static void applyCommand(char* text) {
  // Optional servo number first, then the value.
  long first = 0, second = 0;
  int count = sscanf(text, "%ld %ld", &first, &second);
  if (count < 1) {
    Serial.println(F("Not a number, try e.g. 90 or 2 1500"));
    return;
  }

  int servoNumber = 1;
  long value = first;
  if (count == 2) {
    servoNumber = (int)first;
    value = second;
  }
  if (servoNumber != 1 && servoNumber != 2) {
    Serial.println(F("Servo number must be 1 or 2"));
    return;
  }

  Servo& servo = (servoNumber == 1) ? claw : arm;

  Serial.print(F("Servo "));
  Serial.print(servoNumber);
  if (value >= MIN_DEGREES && value <= MAX_DEGREES) {
    servo.write((int)value);
    Serial.print(F(" -> "));
    Serial.print(value);
    Serial.print(F(" degrees ("));
    Serial.print(servo.readMicroseconds());
    Serial.println(F(" us)"));
  } else if (value >= SERVO_MIN_PULSE_MICRO_SECONDS && value <= SERVO_MAX_PULSE_MICRO_SECONDS) {
    servo.writeMicroseconds((int)value);
    Serial.print(F(" -> "));
    Serial.print(value);
    Serial.println(F(" us"));
  } else {
    Serial.println(F(": value must be 0..180 degrees or 700..2300 us"));
  }
}

void loop() {
  // Read characters until Enter. Works with any Serial Monitor line ending.
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLength > 0) {
        line[lineLength] = '\0';
        applyCommand(line);
        lineLength = 0;
      }
    } else if (lineLength < sizeof(line) - 1) {
      line[lineLength++] = c;
    }
  }
}
