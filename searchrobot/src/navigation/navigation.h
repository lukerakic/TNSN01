#pragma once
#include "../utils/state.h"
#include "cell.h"
#include <Arduino.h>
#include <stdint.h>

void navigationStart();

// Start shortest-path exit navigation from the currently tracked coordinate and heading.
bool navigationStartExiting();

// Stop and run the servo grab and lift sequence, then go to STOPPED.
void navigationStartGrabbing();
 
void doNavigationRoutine(STATE state);