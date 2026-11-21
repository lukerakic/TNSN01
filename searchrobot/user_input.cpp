#include "user_input.h"

static INPUT_STATE state;

const char* userInputStateName(INPUT_STATE state) {
  switch (state) {
    case INPUT_STATE::NAVIGATING:  return "NAVIGATING";
    case INPUT_STATE::CALIBRATING: return "CALIBRATING";
    case INPUT_STATE::STOPPED:     return "STOPPED";
  }
  return "UNKNOWN";
}

INPUT_STATE userInputGetStatus(){
    return state;
}

void userInputSetStatus(){
    if (digitalRead(INPUT_PIN_TOGGLE_DRIVE) == LOW) {
        state = INPUT_STATE::NAVIGATING;
    } else if (digitalRead(INPUT_PIN_TOGGLE_CALIBRATE) == LOW) {
        state = INPUT_STATE::CALIBRATING;
    } else {
        state = INPUT_STATE::STOPPED;
    }
}

void userInputInit(){
    pinMode(INPUT_PIN_TOGGLE_DRIVE, INPUT_PULLUP);
    pinMode(INPUT_PIN_TOGGLE_CALIBRATE, INPUT_PULLUP);

    attachInterrupt(digitalPinToInterrupt(INPUT_PIN_TOGGLE_DRIVE), userInputSetStatus, CHANGE);
    attachInterrupt(digitalPinToInterrupt(INPUT_PIN_TOGGLE_CALIBRATE), userInputSetStatus, CHANGE);
}