#pragma once
#include "../utils/state.h"
#include <Arduino.h>

void navigationStart();

// Stop and run the servo grab and lift sequence, then go to STOPPED.
void navigationStartGrabbing();
 
void doNavigationRoutine(STATE state);