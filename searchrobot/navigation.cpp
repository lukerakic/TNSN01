#include "user_input.h"
#include "linesensor.h"
#include "drive.h"

void navigationUpdate(void){
    float controlSignal = linesensorReadControlSignal();
    if (driveToggle) {
        uint8_t controlSignalToMotorSpeedAdjustment = (uint8_t)(controlSignal * 255.0f / 5000.0f + 0.5f);
        driveUpdateMotorSpeed(controlSignalToMotorSpeedAdjustment);
    }
}