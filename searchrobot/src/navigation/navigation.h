#pragma once
#include "../utils/state.h"
#include "cell.h"
#include <Arduino.h>
#include <stdint.h>

void navigationStart();

// Start shortest-path exit navigation from a 0-based maze coordinate and heading.
bool navigationStartExiting(uint8_t row, uint8_t col, DIRECTIONS heading);

// Stop and run the servo grab and lift sequence, then go to STOPPED.
void navigationStartGrabbing();
 
void doNavigationRoutine(STATE state);