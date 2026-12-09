#include "serial_input.h"
#include "user_input.h"
#include "../servo/servos.h"
#include "../utils/debug.h"
#include "../navigation/navigation.h"

#if SERIAL_INPUT_ENABLED

#define SERIAL_INPUT_LINE_LENGTH 24

#define SERIAL_INPUT_SERVO_NUMBER_CLAW 1
#define SERIAL_INPUT_SERVO_NUMBER_ARM 2

#define SERIAL_INPUT_MIN_DEGREES 0
#define SERIAL_INPUT_MAX_DEGREES 180

static char line[SERIAL_INPUT_LINE_LENGTH];
static uint8_t lineLength = 0;

void serialInputPrintHelp(){
  DEBUG_PRINTLN(F("Commands: 'drive' starts navigating, 'stop' stops it (switches off)"));
  DEBUG_PRINTLN(F("'exit' starts shortest-path exit from the tracked pose while navigating"));
  DEBUG_PRINTLN(F("Servo commands (IDLE mode): <value> for claw, or <1 claw|2 arm> <value>"));
  DEBUG_PRINTLN(F("Value 0..180 = degrees, "), SERVO_MIN_PULSE_MICRO_SECONDS, F(".."), SERVO_MAX_PULSE_MICRO_SECONDS, F(" = pulse in us"));
}

static const char* serialInputSkipSpaces(const char* text){
  while (*text == ' ' || *text == '\t') text++;
  return text;
}

// If text starts with word (any case, leading spaces allowed) followed by the end or a
// space, returns the rest of the text after the word. Otherwise returns nullptr.
static const char* serialInputMatchWord(const char* text, const __FlashStringHelper* word){
  PGM_P wordInFlash = reinterpret_cast<PGM_P>(word);
  size_t wordLength = strlen_P(wordInFlash);
  text = serialInputSkipSpaces(text);
  if (strncasecmp_P(text, wordInFlash, wordLength) != 0) return nullptr;
  const char* rest = text + wordLength;
  if (*rest != '\0' && *rest != ' ' && *rest != '\t') return nullptr;
  return rest;
}

static void serialInputApplyDriveCommand(){
  if (userInputIsSerialDriveOn()){
    DEBUG_PRINTLN(F("Already driving, type 'stop' to stop"));
  } else if (userInputGetState() != MODE::IDLE){
    DEBUG_PRINTLN(F("'drive' ignored: turn off the drive and calibrate switches first"));
  } else {
    userInputSetSerialDrive(true);
    DEBUG_PRINTLN(F("Driving started from terminal, type 'stop' to stop"));
  }
}

static void serialInputApplyStopCommand(){
  if (userInputIsSerialDriveOn()){
    userInputSetSerialDrive(false);
    DEBUG_PRINTLN(F("Driving stopped"));
  } else if (userInputGetState() == MODE::NAVIGATING){
    DEBUG_PRINTLN(F("Driving was started with the switch, turn the switch off to stop"));
  } else {
    DEBUG_PRINTLN(F("Not driving"));
  }
}

// restAfterWord is the text after 'exit'.
static void serialInputApplyExitCommand(const char* restAfterWord){
  if (*serialInputSkipSpaces(restAfterWord) != '\0'){
    DEBUG_PRINTLN(F("Usage: exit"));
    return;
  }
  if (userInputGetState() != MODE::NAVIGATING){
    DEBUG_PRINTLN(F("'exit' ignored: start navigation with 'drive' or the switch first"));
    return;
  }

  if (!navigationStartExiting()){
    DEBUG_PRINTLN(F("'exit' failed: no open passage from the tracked pose"));
    return;
  }
}

static void serialInputApplyCommand(const char* text){
  // Optional servo number first, then the value.
  char* endOfFirst;
  long first = strtol(text, &endOfFirst, 10);
  if (endOfFirst == text){
    DEBUG_PRINTLN(F("Not a number, try e.g. 50 or 2 170"));
    return;
  }
  char* endOfSecond;
  long second = strtol(endOfFirst, &endOfSecond, 10);
  bool hasSecondNumber = endOfSecond != endOfFirst;

  int servoNumber = SERIAL_INPUT_SERVO_NUMBER_CLAW;
  long value = first;
  if (hasSecondNumber){
    servoNumber = (int)first;
    value = second;
  }
  if (servoNumber != SERIAL_INPUT_SERVO_NUMBER_CLAW && servoNumber != SERIAL_INPUT_SERVO_NUMBER_ARM){
    DEBUG_PRINTLN(F("Servo number must be 1 (claw) or 2 (arm)"));
    return;
  }
  bool isClaw = servoNumber == SERIAL_INPUT_SERVO_NUMBER_CLAW;

  DEBUG_PRINT(isClaw ? F("Claw") : F("Arm"));
  if (value >= SERIAL_INPUT_MIN_DEGREES && value <= SERIAL_INPUT_MAX_DEGREES){
    if (isClaw) servosSetClawAngle((uint8_t)value);
    else        servosSetArmAngle((uint8_t)value);
    DEBUG_PRINTLN(F(" -> "), value, F(" degrees ("), isClaw ? servosGetClawMicroSeconds() : servosGetArmMicroSeconds(), F(" us)"));
  } else if (value >= SERVO_MIN_PULSE_MICRO_SECONDS && value <= SERVO_MAX_PULSE_MICRO_SECONDS){
    if (isClaw) servosSetClawMicroSeconds((uint16_t)value);
    else        servosSetArmMicroSeconds((uint16_t)value);
    DEBUG_PRINTLN(F(" -> "), value, F(" us"));
  } else {
    DEBUG_PRINTLN(F(": value must be 0..180 degrees or "), SERVO_MIN_PULSE_MICRO_SECONDS, F(".."), SERVO_MAX_PULSE_MICRO_SECONDS, F(" us"));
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
    if (serialInputMatchWord(line, F("drive"))){
      serialInputApplyDriveCommand();
      continue;
    }
    if (serialInputMatchWord(line, F("stop"))){
      serialInputApplyStopCommand();
      continue;
    }
    const char* restAfterExit = serialInputMatchWord(line, F("exit"));
    if (restAfterExit){
      serialInputApplyExitCommand(restAfterExit);
      continue;
    }

    if (userInputGetState() != MODE::IDLE){
      DEBUG_PRINTLN(F("Servo command ignored: only works while not driving or calibrating"));
      continue;
    }
    serialInputApplyCommand(line);
  }
}

#else

void serialInputPrintHelp(){}
void doSerialInputRoutine(){}

#endif
