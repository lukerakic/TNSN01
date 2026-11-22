#include "src/utils/state.h"

static STATE state = STATE::STOPPED;

STATE stateGetState(){
    return state;
}

void stateSetState(STATE newState){
    state = newState;
}