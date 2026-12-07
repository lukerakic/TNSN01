// Encoder test: turn each wheel by hand. Serial Monitor prints a line only
// when a wheel is turning. Same pins and settings as searchrobot/src/drive/drive.h.
//
// Turning the left wheel should print "LEFT wheel turning", the right "RIGHT".
// Nothing at all while turning: no signal reaches the pin (wire, 5V, GND).
// "pin changed" but no ticks: the signal is there but isn't being counted.

#define INPUT_PIN_LEFT_IS_DRIVING 3     // interrupt-capable on Leonardo
#define INPUT_PIN_RIGHT_IS_DRIVING 7    // interrupt-capable on Leonardo

// Motor pins, held LOW so the wheels can't drive during the test.
const uint8_t MOTOR_PINS[] = {5, 6, 11, 13};

#define PRINT_INTERVAL_MILLI_SECONDS 100

volatile unsigned long leftTicks = 0;
volatile unsigned long rightTicks = 0;

void leftISR()  { leftTicks++; }
void rightISR() { rightTicks++; }

void setup() {
  for (uint8_t i = 0; i < sizeof(MOTOR_PINS); i++) {
    pinMode(MOTOR_PINS[i], OUTPUT);
    digitalWrite(MOTOR_PINS[i], LOW);
  }

  Serial.begin(9600);
  // The Leonardo's USB serial needs a moment after reset. Wait up to 3 s
  // for Serial Monitor, then run anyway.
  while (!Serial && millis() < 3000) {}

  pinMode(INPUT_PIN_LEFT_IS_DRIVING, INPUT_PULLUP);
  pinMode(INPUT_PIN_RIGHT_IS_DRIVING, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(INPUT_PIN_LEFT_IS_DRIVING), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(INPUT_PIN_RIGHT_IS_DRIVING), rightISR, RISING);

  Serial.println("Encoder test running. Turn a wheel by hand.");
  Serial.print("Left pin 3 now: ");
  Serial.print(digitalRead(INPUT_PIN_LEFT_IS_DRIVING));
  Serial.print("   Right pin 7 now: ");
  Serial.println(digitalRead(INPUT_PIN_RIGHT_IS_DRIVING));
}

void loop() {
  static unsigned long lastLeft = 0, lastRight = 0;
  static int lastPinL = -1, lastPinR = -1;
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint < PRINT_INTERVAL_MILLI_SECONDS) return;
  lastPrint = millis();

  noInterrupts();
  unsigned long left = leftTicks;
  unsigned long right = rightTicks;
  interrupts();
  int pinL = digitalRead(INPUT_PIN_LEFT_IS_DRIVING);
  int pinR = digitalRead(INPUT_PIN_RIGHT_IS_DRIVING);

  // Only print when something changed
  if (left != lastLeft) {
    Serial.print("LEFT wheel turning: +");
    Serial.print(left - lastLeft);
    Serial.print(" ticks (total ");
    Serial.print(left);
    Serial.println(")");
  }
  if (right != lastRight) {
    Serial.print("RIGHT wheel turning: +");
    Serial.print(right - lastRight);
    Serial.print(" ticks (total ");
    Serial.print(right);
    Serial.println(")");
  }
  // Signal changed level but no tick counted: the wire works, the counting doesn't
  if (left == lastLeft && lastPinL != -1 && pinL != lastPinL) {
    Serial.print("Left pin 3 changed to ");
    Serial.println(pinL);
  }
  if (right == lastRight && lastPinR != -1 && pinR != lastPinR) {
    Serial.print("Right pin 7 changed to ");
    Serial.println(pinR);
  }

  lastLeft = left;
  lastRight = right;
  lastPinL = pinL;
  lastPinR = pinR;
}
