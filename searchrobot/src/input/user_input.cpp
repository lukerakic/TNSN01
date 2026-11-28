#include "user_input.h"

#define DEBOUNCE_TIME_MS 30

static INPUT_STATE state = INPUT_STATE::IDLE;
static INPUT_STATE candidate = INPUT_STATE::IDLE;
static unsigned long timeWhenCandidateLastUpdated = 0;

void userInputUpdateStatus(){
    INPUT_STATE loopReadingState = INPUT_STATE::IDLE;
    if (digitalRead(INPUT_PIN_TOGGLE_DRIVE) == LOW) {
        loopReadingState = INPUT_STATE::NAVIGATING;
    } else if (digitalRead(INPUT_PIN_TOGGLE_CALIBRATE) == LOW) {
        loopReadingState = INPUT_STATE::CALIBRATING;
    } else {
        loopReadingState = INPUT_STATE::IDLE;
    }

    if(loopReadingState != candidate){
        candidate = loopReadingState;
        timeWhenCandidateLastUpdated = millis();
        return;
    }
    if ((millis() - timeWhenCandidateLastUpdated) > DEBOUNCE_TIME_MS){
        state = candidate;
    }
}

INPUT_STATE userInputGetState(){
    return state;
}


void userInputInit(){
    pinMode(INPUT_PIN_TOGGLE_DRIVE, INPUT_PULLUP);
    pinMode(INPUT_PIN_TOGGLE_CALIBRATE, INPUT_PULLUP);
}