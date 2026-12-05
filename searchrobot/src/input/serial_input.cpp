#include "serial_input.h"
#include "user_input.h"
#include "../servo/servos.h"

#define SERIAL_INPUT_LINE_LENGTH 24

#define SERIAL_INPUT_SERVO_NUMBER_CLAW 1
#define SERIAL_INPUT_SERVO_NUMBER_ARM 2

#define SERIAL_INPUT_MIN_DEGREES 0
#define SERIAL_INPUT_MAX_DEGREES 180

static char line[SERIAL_INPUT_LINE_LENGTH];
static uint8_t lineLength = 0;

void serialInputPrintHelp(){
  Serial.println(F("Commands: 'drive' starts navigating, 'stop' stops it (switches off)"));
  Serial.println(F("TEMP: 'grab' runs grab and lift (IDLE mode)")); // TEMP
  Serial.println(F("Servo commands (IDLE mode): <value> for claw, or <1 claw|2 arm> <value>"));
  Serial.print(F("Value 0..180 = degrees, "));
  Serial.print(SERVO_MIN_PULSE_MICRO_SECONDS);
  Serial.print(F(".."));
  Serial.print(SERVO_MAX_PULSE_MICRO_SECONDS);
  Serial.println(F(" = pulse in us"));
}

static void serialInputApplyDriveCommand(){
  if (userInputIsSerialDriveOn()){
    Serial.println(F("Already driving, type 'stop' to stop"));
  } else if (userInputGetState() != MODE::IDLE){
    Serial.println(F("'drive' ignored: turn off the drive and calibrate switches first"));
  } else {
    userInputSetSerialDrive(true);
    Serial.println(F("Driving started from terminal, type 'stop' to stop"));
  }
}

static void serialInputApplyStopCommand(){
  if (userInputIsSerialDriveOn()){
    userInputSetSerialDrive(false);
    Serial.println(F("Driving stopped"));
  } else if (userInputGetState() == MODE::NAVIGATING){
    Serial.println(F("Driving was started with the switch, turn the switch off to stop"));
  } else {
    Serial.println(F("Not driving"));
  }
}

static void serialInputApplyCommand(char* text){
  // Optional servo number first, then the value.
  long first = 0, second = 0;
  int count = sscanf(text, "%ld %ld", &first, &second);
  if (count < 1){
    Serial.println(F("Not a number, try e.g. 50 or 2 170"));
    return;
  }

  int servoNumber = SERIAL_INPUT_SERVO_NUMBER_CLAW;
  long value = first;
  if (count == 2){
    servoNumber = (int)first;
    value = second;
  }
  if (servoNumber != SERIAL_INPUT_SERVO_NUMBER_CLAW && servoNumber != SERIAL_INPUT_SERVO_NUMBER_ARM){
    Serial.println(F("Servo number must be 1 (claw) or 2 (arm)"));
    return;
  }
  bool isClaw = servoNumber == SERIAL_INPUT_SERVO_NUMBER_CLAW;

  Serial.print(isClaw ? F("Claw") : F("Arm"));
  if (value >= SERIAL_INPUT_MIN_DEGREES && value <= SERIAL_INPUT_MAX_DEGREES){
    if (isClaw) servosSetClawAngle((uint8_t)value);
    else        servosSetArmAngle((uint8_t)value);
    Serial.print(F(" -> "));
    Serial.print(value);
    Serial.print(F(" degrees ("));
    Serial.print(isClaw ? servosGetClawMicroSeconds() : servosGetArmMicroSeconds());
    Serial.println(F(" us)"));
  } else if (value >= SERVO_MIN_PULSE_MICRO_SECONDS && value <= SERVO_MAX_PULSE_MICRO_SECONDS){
    if (isClaw) servosSetClawMicroSeconds((uint16_t)value);
    else        servosSetArmMicroSeconds((uint16_t)value);
    Serial.print(F(" -> "));
    Serial.print(value);
    Serial.println(F(" us"));
  } else {
    Serial.print(F(": value must be 0..180 degrees or "));
    Serial.print(SERVO_MIN_PULSE_MICRO_SECONDS);
    Serial.print(F(".."));
    Serial.print(SERVO_MAX_PULSE_MICRO_SECONDS);
    Serial.println(F(" us"));
  }
}

void doSerialInputRoutine(){
  // Read characters until Enter. Works with any Serial Monitor line ending.
  while (Serial.available() > 0){
    char c = Serial.read();
    if (c != '\n' && c != '\r'){
      if (lineLength < SERIAL_INPUT_LINE_LENGTH - 1) line[lineLength++] = c;
      continue;
    }
    if (lineLength == 0) continue;
    line[lineLength] = '\0';
    lineLength = 0;

    // Drive commands work in any mode, so 'stop' can stop the robot.
    char word[8];
    if (sscanf(line, "%7s", word) == 1){
      if (strcasecmp(word, "drive") == 0){
        serialInputApplyDriveCommand();
        continue;
      }
      if (strcasecmp(word, "stop") == 0){
        serialInputApplyStopCommand();
        continue;
      }
      if (strcasecmp(word, "grab") == 0){ // TEMP: run grab and lift from the terminal
        if (userInputGetState() != MODE::IDLE){ // TEMP
          Serial.println(F("'grab' ignored: only works while not driving or calibrating")); // TEMP
        } else { // TEMP
          servosStartGrabAndLift(); // TEMP: doServosGrabAndLiftRoutine() runs it in IDLE, see searchrobot.ino
          Serial.println(F("Grab and lift started")); // TEMP
        } // TEMP
        continue; // TEMP
      } // TEMP
    }

    if (userInputGetState() != MODE::IDLE){
      Serial.println(F("Servo command ignored: only works while not driving or calibrating"));
      continue;
    }
    serialInputApplyCommand(line);
  }
}
