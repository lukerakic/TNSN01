#include "navigation.h"
#include "linesensor.h"
#include "drive.h"
 

static const float KP = 1.0f;
static const float KD = 0.00f;
static const float D_FILTER = 0.3f;
static const float MAX_STEERING = 127.0f;
static const unsigned long MIN_UPDATE_INTERVAL_US = 5000;
 
static float lastError = 0.0f;
static float filteredDerivative = 0.0f;
static unsigned long lastUpdateUs = 0;
 
void navigationReset(void) {
  lastError = linesensorGetError();
  filteredDerivative = 0.0f;
  lastUpdateUs = micros();
  driveSetSteering(0);
}
 
void navigationUpdate(void) {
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
  float steering = constrain(output * MAX_STEERING, -MAX_STEERING, MAX_STEERING);
  driveSetSteering((int8_t)round(steering));
}
 