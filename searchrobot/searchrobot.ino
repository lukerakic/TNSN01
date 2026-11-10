#define forward_pin 12
#define backward_pin 8
#define right_forward 6
#define right_backward 9
#define left_forward 10
#define left_backward 11

const int motorSpeed = 200;  // 0-255

enum Direction { STOPPED, FORWARD, BACKWARD };
Direction currentDir = STOPPED;

void setup() {
  // put your setup code here, to run once:
    Serial.begin(9600);
    Serial.println("Starting");
    pinMode(LED_BUILTIN, OUTPUT); 
    pinMode(forward_pin, INPUT_PULLUP); // pull up resistor so wire to ground
    pinMode(backward_pin, INPUT_PULLUP); // pull up resistor so wire to ground
    pinMode(right_forward, OUTPUT);
    pinMode(left_forward, OUTPUT);
    pinMode(right_backward, OUTPUT);
    pinMode(left_backward, OUTPUT);
    setDirection(STOPPED);
    
    digitalWrite(LED_BUILTIN, LOW);
    

}

void loop() {
  // put your main code here, to run repeatedly:
  int forward = digitalRead(forward_pin);
  int backward = digitalRead(backward_pin);

  //Serial.println(go);
  Direction newDir;
  // Since it is a pull up resistor and button connected to ground
  // LOW means its active/selected and HIGH when not selected
  if (forward == LOW && backward == HIGH) {
    newDir = FORWARD;
  } else if (backward == LOW && forward == HIGH) {
    newDir = BACKWARD;
  } else {
    newDir = STOPPED;  // neither high, or both high (conflicting)
  }

  // Only act when the direction changes
  if (newDir != currentDir) {
    setDirection(newDir);
    currentDir = newDir;
  }
}
void setDirection(Direction dir) {
  // Turn everything off first so both directions are never active together
  analogWrite(right_forward, 0);
  analogWrite(left_forward, 0);
  analogWrite(right_backward, 0);
  analogWrite(left_backward, 0);

  if (dir == FORWARD) {
    analogWrite(right_forward, motorSpeed);
    analogWrite(left_forward, motorSpeed);
  } else if (dir == BACKWARD) {
    analogWrite(right_backward, motorSpeed);
    analogWrite(left_backward, motorSpeed);
  }
}