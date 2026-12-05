#include "serial_input.h"
#include "user_input.h"
#include "../servo/servos.h"
#include "../navigation/navigation.h"
#include "../navigation/maze_data.h"

#define SERIAL_INPUT_LINE_LENGTH 24

#define SERIAL_INPUT_SERVO_NUMBER_CLAW 1
#define SERIAL_INPUT_SERVO_NUMBER_ARM 2

#define SERIAL_INPUT_MIN_DEGREES 0
#define SERIAL_INPUT_MAX_DEGREES 180

static char line[SERIAL_INPUT_LINE_LENGTH];
static uint8_t lineLength = 0;

void serialInputPrintHelp(){
  Serial.println(F("Commands: 'drive' starts navigating, 'stop' stops it (switches off)"));
  Serial.println(F("'exit <row> <col> <N|E|S|W>' starts shortest-path exit navigation (0-based, while navigating)"));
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

static void serialInputApplyExitCommand(const char* text){
  long row = 0;
  long col = 0;
  char headingText[8];
  char extra;
  int count = sscanf(text, "%*7s %ld %ld %7s %c", &row, &col, headingText, &extra);
  if (count != 3){
    Serial.println(F("Usage: exit <row> <col> <N|E|S|W> (0-based coordinates)"));
    return;
  }
  if (userInputGetState() != MODE::NAVIGATING){
    Serial.println(F("'exit' ignored: start navigation with 'drive' or the switch first"));
    return;
  }
  if (row < 0 || row >= MAZE_ROWS || col < 0 || col >= MAZE_COLS){
    Serial.print(F("Coordinates must be within rows 0.."));
    Serial.print(MAZE_ROWS - 1);
    Serial.print(F(" and columns 0.."));
    Serial.println(MAZE_COLS - 1);
    return;
  }
  DIRECTIONS heading;
  if (strcasecmp(headingText, "N") == 0 || strcasecmp(headingText, "NORTH") == 0){
    heading = DIRECTIONS::NORTH;
  } else if (strcasecmp(headingText, "E") == 0 || strcasecmp(headingText, "EAST") == 0){
    heading = DIRECTIONS::EAST;
  } else if (strcasecmp(headingText, "S") == 0 || strcasecmp(headingText, "SOUTH") == 0){
    heading = DIRECTIONS::SOUTH;
  } else if (strcasecmp(headingText, "W") == 0 || strcasecmp(headingText, "WEST") == 0){
    heading = DIRECTIONS::WEST;
  } else {
    Serial.println(F("Heading must be N, E, S, or W"));
    return;
  }

  if (!navigationStartExiting((uint8_t)row, (uint8_t)col, heading)){
    Serial.println(F("No open passage from the supplied cell in that heading"));
    return;
  }

  Serial.print(F("Exiting from row="));
  Serial.print(row);
  Serial.print(F(" col="));
  Serial.print(col);
  Serial.print(F(" heading="));
  Serial.println(headingText);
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
      if (strcasecmp(word, "exit") == 0){
        serialInputApplyExitCommand(line);
        continue;
      }
    }

    if (userInputGetState() != MODE::IDLE){
      Serial.println(F("Servo command ignored: only works while not driving or calibrating"));
      continue;
    }
    serialInputApplyCommand(line);
  }
}
