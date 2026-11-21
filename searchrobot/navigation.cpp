#include "user_input.h"
#include "linesensor.h"
#include "drive.h"

void navigationUpdate(void){
    float controlSignal = linesensorReadControlSignal();
    if (driveToggle) {
        int8_t controlSignalToMotorSpeedAdjustment = (int8_t)round(constrain(controlSignal, -127.0f, 127.0f)); 
        driveSetSteering(controlSignalToMotorSpeedAdjustment);
    }
}