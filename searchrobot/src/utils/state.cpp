#include "state.h"

static STATE state = STATE::STOPPED;

STATE stateGetState(){
    return state;
}

void stateSetState(STATE newState){
    state = newState;
}

const char* stateToString(STATE state) {
    switch (state) {
        case STATE::FOLLOWING:   return "FOLLOWING";
        case STATE::EXAMING:     return "EXAMING";
        case STATE::ALIGNING:        return "ALIGNING";
        case STATE::TURNING:         return "TURNING";
        case STATE::BLIND_TRAVERSAL: return "BLIND_TRAVERSAL";
        case STATE::RECOVERING:      return "RECOVERING";
        case STATE::APPROACHING: return "APPROACHING";
        case STATE::GRABBING:    return "GRABBING";
        case STATE::EXITING:     return "EXITING";
        case STATE::STOPPED:     return "STOPPED";
        case STATE::UNKNOWN:     return "UNKNOWN";
    }
    return "UNKNOWN";
}