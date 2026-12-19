#pragma once
#include <Arduino.h>

enum class STATE{
    FOLLOWING,
    EXAMING,
    ALIGNING,
    TURNING,
    BLIND_TRAVERSAL,
    RECOVERING,
    APPROACHING,
    GRABBING,
    STOPPED,
    UNKNOWN,
};

STATE stateGetState();

void stateSetState(STATE newState);

const __FlashStringHelper* stateToString(STATE state);

