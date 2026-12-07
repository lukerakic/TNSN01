#pragma once

enum class STATE{
    FOLLOWING,
    EXAMING,
    ALIGNING,
    TURNING,
    BLIND_TRAVERSAL,
    RECOVERING,
    APPROACHING,
    GRABBING,
    EXITING,
    STOPPED,
    UNKNOWN,
};

STATE stateGetState();

void stateSetState(STATE newState);

const char* stateToString(STATE state);

