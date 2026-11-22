#include "src/navigation/navigation.h"
#include "src/sensor/linesensor.h"
#include "src/drive/drive.h"
#include "src/utils/state.h"

#define COUNTS_PER_REV 960.0;
#define WHEEL_DIMATER_MM 65.0;
#define MAX_STEERING 127.0f;
#define MIN_UPDATE_INTERVAL_US 5000;
#define KP 1.0f;
#define KD 0.00f;
#define D_FILTER 0.3f;
 
static float lastError = 0.0f;
static float filteredDerivative = 0.0f;
static unsigned long lastUpdateUs = 0;
 
void navigationReset() {
  lastError = linesensorGetError();
  filteredDerivative = 0.0f;
  lastUpdateUs = micros();
  driveSetSteering(0);
}
 
void doActionFollowing() {
  unsigned long now = micros();
  unsigned long elapsedUs = now - lastUpdateUs;
  if (elapsedUs < MIN_UPDATE_INTERVAL_US) {
    return;
  }
  lastUpdateUs = now;
 
  float dt = elapsedUs / 1000000.0f;
  float error = linesensorGetError();
  float derivative = (error - lastError) / dt;
  lastError = error;
  filteredDerivative += D_FILTER * (derivative - filteredDerivative);
 
  float output = KP * error + KD * filteredDerivative;
  float steering = constrain(output * MAX_STEERING, -MAX_STEERING, MAX_STEERING); //this is connected to TODO on drive.cpp:38
  driveSetSteering((int8_t)round(steering));
}

void doActionStopped(){
  navigationReset();
  driveSetBaseSpeed(0);
}

void navigationUpdate() {
  switch (stateGetState())
  {
  case STATE::FOLLOWING:
    doActionFollowing();
    break;
  case STATE::STOPPED:
    navigationReset();
    break;
  default:
    break;
  }
}

NAVIGATION_STATE navigationGetState(){
  return state;
}
 