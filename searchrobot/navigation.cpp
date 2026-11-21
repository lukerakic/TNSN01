#include "navigation.h"
#include "linesensor.h"
#include "drive.h"


static const float KP = 1.0f;
static const float KD = 0.00f;
static const float D_FILTER = 0.3f;
const float COUNTS_PER_REV = 960.0;
const float WHEEL_DIMATER_MM = 65.0;
static const float MAX_STEERING = 127.0f;
static const unsigned long MIN_UPDATE_INTERVAL_US = 5000;
 
static float lastError = 0.0f;
static float filteredDerivative = 0.0f;
static unsigned long lastUpdateUs = 0;
static NAVIGATION_STATE state = NAVIGATION_STATE::STOPPED;
 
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
  switch (state)
  {
  case NAVIGATION_STATE::FOLLOWING:
    doActionFollowing();
    break;
  case NAVIGATION_STATE::STOPPED:
    navigationReset();
    break;
  default:
    break;
  }
}

NAVIGATION_STATE navigationGetState(){
  return state;
}

const char* navigationStateName(NAVIGATION_STATE state) {
  switch (state) {
    case NAVIGATION_STATE::FOLLOWING:  return "FOLLOWING";
    case NAVIGATION_STATE::TURNING:    return "TURNING";
    case NAVIGATION_STATE::RECOVERING: return "RECOVERING";
    case NAVIGATION_STATE::STOPPED:    return "STOPPED";
  }
  return "UNKNOWN";
}
 