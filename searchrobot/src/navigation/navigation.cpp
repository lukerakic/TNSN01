#include "navigation.h"
#include "../sensor/linesensor.h"
#include "../drive/drive.h"
#include "../utils/state.h"
#include "cell.h"
#include "maze_data.h"

#define COUNTS_PER_REV 960.0  
#define WHEEL_DIMATER_MM 65.0
#define MAX_STEERING 127.0f
#define MIN_UPDATE_INTERVAL_US 5000



static Coordinate currentCoordinate = START_CELL_COORDINATE;

 
void navigationReset() {
}
 
void doFollowingRoutine() {
 
}

void doExamingRoutine(){

  LINE_FEATURE capturedLineFeature = linesensorConsumeLineFeature();
  
}

void doTurningRoutine(){
  //keep keping
}

void doRecoveringRoutine(){
  //keep turning in some way to see if the 
}

void doDefaultRoutine(){
  navigationReset();

}

void doNavigationRoutine(STATE state) {
  switch (state)
  {
  case STATE::READY:
    doReadyRoutine();
    break;

  case STATE::FOLLOWING:
    doFollowingRoutine();
    break;

  case STATE::EXAMING:
    doExamingRoutine();
    break;

  case STATE::TURNING:
    doTurningRoutine();
    break;

  case STATE::RECOVERING:
    doRecoveringRoutine();
    break;

  default: //CALIBRATING, STOPPED, UNKNOWN,
    doDefaultRoutine();
    break;
  }
}


/*
 unsigned long currentTimeInMicroSeconds  = micros();
  unsigned long deltaTimeInMicroSeconds = now - lastTimeWhenMeasuredDistanceInMicroSeconds;
  if (elapsedUs < MIN_UPDATE_INTERVAL_US) {
    return;
  }
  lastUpdateUs = now;
 
  unsigned float deltaTime = elapsedUs / 1000000.0f;
  float error = linesensorGetError();
  float derivative = (error - lastError) / dt;
  lastError = error;
  filteredDerivative += D_FILTER * (derivative - filteredDerivative);
 
  float output = KP * error + KD * filteredDerivative;
  float steering = constrain(output * MAX_STEERING, -MAX_STEERING, MAX_STEERING); //this is connected to TODO on drive.cpp:38
  driveSetSteering((int8_t)round(steering));*/