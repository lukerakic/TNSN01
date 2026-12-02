#include "servos.h"
#include <Servo.h>

static Servo servo1;
static Servo servo2;

void servosInit(){
  servo1.attach(SERVO_PIN_1);
  servo2.attach(SERVO_PIN_2);
  servo1.write(SERVO_START_ANGLE_DEGREES);
  servo2.write(SERVO_START_ANGLE_DEGREES);
}

void servo1SetAngle(uint8_t degrees){
  servo1.write(min(degrees, (uint8_t)180));
}

void servo2SetAngle(uint8_t degrees){
  servo2.write(min(degrees, (uint8_t)180));
}
