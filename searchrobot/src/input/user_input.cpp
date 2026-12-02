#include "user_input.h"

#define DEBOUNCE_TIME_MS 30

static MODE state = MODE::IDLE;
static MODE switchState = MODE::IDLE; // debounced switches only
static MODE candidate = MODE::IDLE;
static unsigned long timeWhenCandidateLastUpdated = 0;
static bool serialDriveOn = false;

void userInputUpdateStatus(){
    MODE switchReading = MODE::IDLE;
    if (digitalRead(INPUT_PIN_TOGGLE_DRIVE) == LOW) {
        switchReading = MODE::NAVIGATING;
    } else if (digitalRead(INPUT_PIN_TOGGLE_CALIBRATE) == LOW) {
        switchReading = MODE::CALIBRATING;
    } else {
        switchReading = MODE::IDLE;
    }

    if(switchReading != candidate){
        candidate = switchReading;
        timeWhenCandidateLastUpdated = millis();
    } else if ((millis() - timeWhenCandidateLastUpdated) > DEBOUNCE_TIME_MS && candidate != switchState){
        switchState = candidate;
        serialDriveOn = false; // a switch was really flipped, the switches take over
    }

    // The 'drive' command from the terminal does the same as the drive switch.
    if (switchState == MODE::NAVIGATING || serialDriveOn) {
        state = MODE::NAVIGATING;
    } else {
        state = switchState;
    }
}

MODE userInputGetState(){
    return state;
}

void userInputSetSerialDrive(bool on){
    serialDriveOn = on;
}

bool userInputIsSerialDriveOn(){
    return serialDriveOn;
}


void userInputInit(){
    pinMode(INPUT_PIN_TOGGLE_DRIVE, INPUT_PULLUP);
    pinMode(INPUT_PIN_TOGGLE_CALIBRATE, INPUT_PULLUP);
}
