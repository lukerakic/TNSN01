#include "user_input.h"

#define DEBOUNCE_TIME_MS 30

static MODE state = MODE::IDLE;
static MODE candidate = MODE::IDLE;
static unsigned long timeWhenCandidateLastUpdated = 0;

void userInputUpdateStatus(){
    MODE loopReadingState = MODE::IDLE;
    if (digitalRead(INPUT_PIN_TOGGLE_DRIVE) == LOW) {
        loopReadingState = MODE::NAVIGATING;
    } else if (digitalRead(INPUT_PIN_TOGGLE_CALIBRATE) == LOW) {
        loopReadingState = MODE::CALIBRATING;
    } else {
        loopReadingState = MODE::IDLE;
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

MODE userInputGetState(){
    return state;
}


void userInputInit(){
    pinMode(INPUT_PIN_TOGGLE_DRIVE, INPUT_PULLUP);
    pinMode(INPUT_PIN_TOGGLE_CALIBRATE, INPUT_PULLUP);
}