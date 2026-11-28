#include "state.h"

static STATE state = STATE::STOPPED;

STATE stateGetState(){
    return state;
}

void stateSetState(STATE newState){
    state = newState;
}

char* stateToString(STATE state) {
    switch (state) {
        case STATE::READY:       return "READY";
        case STATE::FOLLOWING:   return "FOLLOWING";
        case STATE::EXAMING:     return "EXAMING";
        case STATE::TURNING:     return "TURNING";
        case STATE::RECOVERING:  return "RECOVERING";
        case STATE::CALIBRATING: return "CALIBRATING";
        case STATE::STOPPED:     return "STOPPED";
        case STATE::UNKNOWN:     return "UNKNOWN";
    }
    return "UNKNOWN";
}