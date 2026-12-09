#include "state.h"

static STATE state = STATE::STOPPED;

STATE stateGetState(){
    return state;
}

void stateSetState(STATE newState){
    state = newState;
}

__attribute__((noinline)) const __FlashStringHelper* stateToString(STATE state) {
    switch (state) {
        case STATE::FOLLOWING:   return F("FOLLOWING");
        case STATE::EXAMING:     return F("EXAMING");
        case STATE::ALIGNING:        return F("ALIGNING");
        case STATE::TURNING:         return F("TURNING");
        case STATE::BLIND_TRAVERSAL: return F("BLIND_TRAVERSAL");
        case STATE::RECOVERING:      return F("RECOVERING");
        case STATE::APPROACHING: return F("APPROACHING");
        case STATE::GRABBING:    return F("GRABBING");
        case STATE::STOPPED:     return F("STOPPED");
        case STATE::UNKNOWN:     return F("UNKNOWN");
    }
    return F("UNKNOWN");
}