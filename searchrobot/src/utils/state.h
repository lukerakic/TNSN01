#pragma once

enum class STATE{
    FOLLOWING,
    EXAMING,
    TURNING,
    RECOVERING,
    STOPPED,
    UNKNOWN,
};

STATE stateGetState();

void stateSetState(STATE newState);

char* stateToString(STATE state);

