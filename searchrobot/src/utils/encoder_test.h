#pragma once
#include <Arduino.h>
#include "../input/user_input.h"

// M4: motor curve test (PWM -> speed per wheel, measured with the encoders), bypasses the speed controller.
// Set to true to compile it in. Starts when the mode switches to NAVIGATING,
// then the robot stands still until the mode changes.
#define ENCODER_TEST false

#if ENCODER_TEST
// Returns true when the test owns this loop iteration (skip navigationStart and the main routine).
bool encoderTestHandleLoop(MODE currentInputState, MODE lastInputState);
#else
inline bool encoderTestHandleLoop(MODE, MODE) { return false; }
#endif
