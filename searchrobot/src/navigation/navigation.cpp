#include "navigation.h"
#include "../sensor/linesensor.h"
#include "../drive/drive.h"
#include "../utils/state.h"
#include "cell.h"
#include "maze_data.h"
#include <Arduino.h>

#define NAVIGATION_USE_MAP false

#define AXEL_LENGTH_MM 100.0f //placeholdervalue  
#define SENSOR_TO_AXEL_LENGTH_MM 50.0f
#define ALIGNING_DISTANCE_MM (SENSOR_TO_AXEL_LENGTH_MM - LINESENSOR_CAPTURE_DISTANCE_PAST_JUNCTION_CENTER_MM)
static_assert(ALIGNING_DISTANCE_MM > 0);
#define DISTANCE_BETWEEN_CELL_CENTERS 300.0f

#define TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES 30.0f
#define TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES 45.0f
#define TURNING_LINE_CENTERED_MAX_ERROR 0.25f

#define MAX_SPEED 200.0 //to be measured
#define MIN_UPDATE_INTERVAL_US 5000

//LOCALIZATION:
static Coordinate currentCoordinate = START_CELL_COORDINATE;
static DIRECTIONS currentHeading = DIRECTIONS::WEST;
static uint8_t indexOfCurrentDirectionInExplorationRoute = 0;

static float averageOdmetryAtLastCapture = 0.0f;

//SPEED:
static float speedAdjustmentValue = 1.0f;

//TURNING:
static float currentAngleOffsetFromAnchorDirection = 0.0f;
static Odometry lastOdometryForAngleCalculation = {0.0, 0.0};
static TURN_ACTION plannedTurnAction = TURN_ACTION::STRAIGHT;

//ALIGNING:
static float targetOdometryWhereAligned = 0.0f;

//UTILS:
static unsigned long stateEntryTimeInMilliSeconds = 0;
static const __FlashStringHelper* stopReason = nullptr;
static LINE_FEATURE lastCapturedLineFeature = LINE_FEATURE::UNKNOWN;

static void navigationTransitionToState(STATE state){
  stateSetState(state);
  stateEntryTimeInMilliSeconds = millis();
  
  switch (state)
  {
    case STATE::FOLLOWING:
      speedAdjustmentValue = 1.0f;
      linesensorSetFeatureDetectionStateToWatching();
      break;
    
    case STATE::EXAMING:
      speedAdjustmentValue = 0.1f;
      break;
    
    case STATE::ALIGNING:
      speedAdjustmentValue = 0.1f;
      targetOdometryWhereAligned = driveGetAverageOdemetry() + ALIGNING_DISTANCE_MM;
      break;
    
    case STATE::TURNING:
      linesensorSetFeatureDetectionStateToOff();
      currentAngleOffsetFromAnchorDirection = 0.0f;
      lastOdometryForAngleCalculation = driveGetOdometry();
      break;
    
    case STATE::STOPPED:
      if (stopReason == nullptr) stopReason = F("no reason");
      Serial.print(F("STOP_REASON: "));
      Serial.print(stopReason);
      Serial.print(F(" COORD: row="));
      Serial.print(currentCoordinate.row);
      Serial.print(F(" col="));
      Serial.print(currentCoordinate.col);
      Serial.print(F(" HEADING: "));
      Serial.print((int) currentHeading);
      Serial.print(F(" INDEX: "));
      Serial.print(indexOfCurrentDirectionInExplorationRoute);
      Serial.print(F(" DIRECTION AT INDEX: "));
      if (indexOfCurrentDirectionInExplorationRoute < EXPLORATION_LEN) {
        Serial.print((int) EXPLORATION_ROUTE[indexOfCurrentDirectionInExplorationRoute]);
      } else {
        Serial.print(F("end"));
      }
      Serial.print(F(" LAST_LINE_FEATURE: "));
      Serial.print((int) lastCapturedLineFeature);
      Serial.print(F(" PLANNED_TURN_ACTION: "));
      Serial.println((int) plannedTurnAction);
      break;

    case STATE::RECOVERING:
    case STATE::UNKNOWN:
    default:
    break;
  }
}

void navigationStart() {
  currentCoordinate = START_CELL_COORDINATE;
  currentHeading = DIRECTIONS::WEST;
  indexOfCurrentDirectionInExplorationRoute = 0;

  averageOdmetryAtLastCapture = driveGetAverageOdemetry();
  
  speedAdjustmentValue = 1.0f;

  currentAngleOffsetFromAnchorDirection = 0.0f;
  lastOdometryForAngleCalculation = driveGetOdometry();
  plannedTurnAction = TURN_ACTION::STRAIGHT;

  targetOdometryWhereAligned = driveGetAverageOdemetry();

  stopReason = nullptr;
  lastCapturedLineFeature = LINE_FEATURE::UNKNOWN;

  linesensorStart();

  navigationTransitionToState(STATE::FOLLOWING);
}
 
static void doFollowingRoutine() {
  LINE_SENSOR_FEATURE_DETECTION_STATE lineSensorState = linesensorGetFeatureDetectionState();
  if (lineSensorState == LINE_SENSOR_FEATURE_DETECTION_STATE::RECORDING || lineSensorState == LINE_SENSOR_FEATURE_DETECTION_STATE::CAPTURED){
    navigationTransitionToState(STATE::EXAMING);
    return;
  }
  if (!linesensorIsLineVisable()){
    navigationTransitionToState(STATE::RECOVERING);
    return;
  }

  float controlSignal = linesensorGetControlSignal();
  float clampedControlSignal = constrain(controlSignal,-1.0,1.0);
  float absClampedControlSignal = fabs(clampedControlSignal);
  float cruiseSpeed = speedAdjustmentValue * MAX_SPEED;
  
  if ( clampedControlSignal > 0){ //GO LEFT -> left wheel is inner and right is outer
    float leftTargetSpeed = cruiseSpeed * (1 - absClampedControlSignal);
    float rightTargetSpeed = cruiseSpeed;
    driveSetTargetMotorSpeed(leftTargetSpeed, rightTargetSpeed);
  } else { //GO RIGHT -> left wheel is outer and right is inner
    float leftTargetSpeed = cruiseSpeed;
    float rightTargetSpeed = cruiseSpeed * (1 - absClampedControlSignal);
    driveSetTargetMotorSpeed(leftTargetSpeed, rightTargetSpeed);
  }
}

TURN_ACTION getDesiredTurnFromExplorationRoute(){
  DIRECTIONS desiredDirection = EXPLORATION_ROUTE[indexOfCurrentDirectionInExplorationRoute];
  TURN_ACTION desiredTurnAction = relativeTurn(currentHeading,desiredDirection);
  return desiredTurnAction;
}

static bool lineFeatureAllowsTurnAction(LINE_FEATURE feature, TURN_ACTION turnAction){
  switch (feature)
  {
  case LINE_FEATURE::LEFT_TURN:
    return turnAction == TURN_ACTION::LEFT;

  case LINE_FEATURE::RIGHT_TURN:
    return turnAction == TURN_ACTION::RIGHT;

  case LINE_FEATURE::LEFT_T:
    return turnAction == TURN_ACTION::LEFT || turnAction == TURN_ACTION::STRAIGHT;

  case LINE_FEATURE::RIGHT_T:
    return turnAction == TURN_ACTION::STRAIGHT || turnAction == TURN_ACTION::RIGHT;

  case LINE_FEATURE::STRAIGHT_T:
    return turnAction == TURN_ACTION::LEFT || turnAction == TURN_ACTION::RIGHT;

  case LINE_FEATURE::CROSSING:
    return turnAction == TURN_ACTION::LEFT || turnAction == TURN_ACTION::STRAIGHT || turnAction == TURN_ACTION::RIGHT;

  case LINE_FEATURE::LINE_END:
    return turnAction == TURN_ACTION::AROUND;

  case LINE_FEATURE::LINE:
  case LINE_FEATURE::MISSING:
  case LINE_FEATURE::UNKNOWN:
  default:
    return false;
  }
}

static void planActionsFromFeatureWithoutMap(LINE_FEATURE feature){
  const TURN_ACTION allTurnActions[] = {TURN_ACTION::STRAIGHT, TURN_ACTION::LEFT, TURN_ACTION::RIGHT, TURN_ACTION::AROUND};
  TURN_ACTION allowedTurnActions[4];
  uint8_t numberOfAllowedTurnActions = 0;

  for (uint8_t i = 0; i < 4; i++){
    if (lineFeatureAllowsTurnAction(feature, allTurnActions[i])){
      allowedTurnActions[numberOfAllowedTurnActions] = allTurnActions[i];
      numberOfAllowedTurnActions++;
    }
  }

  if (numberOfAllowedTurnActions == 0){
    stopReason = F("feature allows no turn action");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  plannedTurnAction = allowedTurnActions[random(numberOfAllowedTurnActions)];
}

static void planActionsFromFeatureWithMap(LINE_FEATURE feature){
  uint8_t cellsMoved = round((driveGetAverageOdemetry() - averageOdmetryAtLastCapture) / DISTANCE_BETWEEN_CELL_CENTERS);

  if (cellsMoved == 0) {
    stopReason = F("cellsMoved == 0");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  } else if (cellsMoved + indexOfCurrentDirectionInExplorationRoute > EXPLORATION_LEN){
    stopReason = F("cellsMoved + indexOfCurrentDirectionInExplorationRoute > EXPLORATION_LEN");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  bool explorationRouteSaysToGoStraightForCellsMoved = true;
  for(int i = indexOfCurrentDirectionInExplorationRoute; i < indexOfCurrentDirectionInExplorationRoute + cellsMoved ; i++){
    explorationRouteSaysToGoStraightForCellsMoved = explorationRouteSaysToGoStraightForCellsMoved && (currentHeading == EXPLORATION_ROUTE[i]);
  }
  if (!explorationRouteSaysToGoStraightForCellsMoved){
    stopReason = F("!explorationRouteSaysToGoStraightForCellsMoved");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return; 
  }

  for(int i = 0; i < cellsMoved; i++){
    currentCoordinate = neighborCoordinate(currentCoordinate, currentHeading);
  }
  indexOfCurrentDirectionInExplorationRoute += cellsMoved;
  
  if (indexOfCurrentDirectionInExplorationRoute == EXPLORATION_LEN){
    stopReason = F("indexOfCurrentDirectionInExplorationRoute == EXPLORATION_LEN");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  TURN_ACTION desiredTurnFromExplorationRoute = getDesiredTurnFromExplorationRoute();

  bool isConflict = !lineFeatureAllowsTurnAction(feature,desiredTurnFromExplorationRoute);

  if(isConflict){
    stopReason = F("desiredTurnFromExplorationRoute not possible at feature");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return; 
  }

  plannedTurnAction = desiredTurnFromExplorationRoute;
}

void planActionsFromFeature(LINE_FEATURE feature){
  if (NAVIGATION_USE_MAP) {
    planActionsFromFeatureWithMap(feature);
  } else {
    planActionsFromFeatureWithoutMap(feature);
  }
}

static void doExamingRoutine(){
  LINE_SENSOR_FEATURE_DETECTION_STATE lineSensorState = linesensorGetFeatureDetectionState();
  if (lineSensorState == LINE_SENSOR_FEATURE_DETECTION_STATE::RECORDING){
    float cruiseSpeed = speedAdjustmentValue * MAX_SPEED;
    driveSetTargetMotorSpeed(cruiseSpeed, cruiseSpeed); //go same direction as before.
    return; //just wait until got captured
  }

  if (lineSensorState == LINE_SENSOR_FEATURE_DETECTION_STATE::CAPTURED){
    LINE_FEATURE capturedLineFeature = linesensorConsumeLineFeature();
    lastCapturedLineFeature = capturedLineFeature;
    if (capturedLineFeature == LINE_FEATURE::UNKNOWN){
      stopReason = F("detector overflow, feature too long");
      navigationTransitionToState(STATE::STOPPED);
      return;
    } else if(capturedLineFeature == LINE_FEATURE::LINE){
      navigationTransitionToState(STATE::FOLLOWING);
      return;
    }

    planActionsFromFeature(capturedLineFeature);
    averageOdmetryAtLastCapture = driveGetAverageOdemetry();
    
    switch (plannedTurnAction)
    {
    case TURN_ACTION::LEFT:
    case TURN_ACTION::RIGHT:
      navigationTransitionToState(STATE::ALIGNING);
      break;
    
    case TURN_ACTION::STRAIGHT:
      navigationTransitionToState(STATE::FOLLOWING);
      break;
    
    case TURN_ACTION::AROUND:
      navigationTransitionToState(STATE::TURNING);
      break;

    default:
      navigationTransitionToState(STATE::STOPPED);
      break;
    }

    
  }
  
}

static void doAligningRoutine(){
  float speed = speedAdjustmentValue * MAX_SPEED;
  driveSetTargetMotorSpeed(speed,speed);
  float leftUntilAligned = targetOdometryWhereAligned - driveGetAverageOdemetry();
  if(leftUntilAligned < 0){
    navigationTransitionToState(STATE::TURNING);
  }
}

static void doTurningRoutine(){
  Odometry currentOdometry = driveGetOdometry();
  float leftWheelDiffrence = currentOdometry.leftMotorDistanceMilliMeter - lastOdometryForAngleCalculation.leftMotorDistanceMilliMeter;
  float rightWheelDiffrence = currentOdometry.rightMotorDistanceMilliMeter - lastOdometryForAngleCalculation.rightMotorDistanceMilliMeter;
  lastOdometryForAngleCalculation = currentOdometry;

  float angleDiffrence = (rightWheelDiffrence - leftWheelDiffrence) * 180 / (PI * AXEL_LENGTH_MM);
  
  currentAngleOffsetFromAnchorDirection += angleDiffrence;
  float targetAngle = turnActionToAngle(plannedTurnAction);
  int8_t targetAngleSign = (plannedTurnAction == TURN_ACTION::LEFT || plannedTurnAction == TURN_ACTION::AROUND ? +1 : -1);
  
  float turnedAngleInTurnDirection = currentAngleOffsetFromAnchorDirection * targetAngleSign;
  float targetAngleMagnitude = fabs(targetAngle);
  bool hasPassedMinimumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude - TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES;
  bool hasPassedMaximumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude + TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES;
  bool isLineCentered = fabs(linesensorGetError()) < TURNING_LINE_CENTERED_MAX_ERROR;

  if (hasPassedMaximumAngle){
    stopReason = F("turn passed max angle without finding line");
    navigationTransitionToState(STATE::STOPPED);
    return;
  }
  
  if (hasPassedMinimumAngle && isLineCentered){
    currentHeading = newHeadingAfterAppliedTurnAction(currentHeading, plannedTurnAction);
    navigationTransitionToState(STATE::FOLLOWING);
    return;
  }

  float speed = speedAdjustmentValue * MAX_SPEED;
  driveSetTargetMotorSpeed(-targetAngleSign * speed, targetAngleSign * speed);
}

static void doRecoveringRoutine(){
  stopReason = F("lost the line, went to recovering state");
  navigationTransitionToState(STATE::STOPPED);
  //keep turning in some way to see if the line is seen again.
}

static void doDefaultRoutine(){
  //maybe just stop?
}

void doNavigationRoutine(STATE state) {
  switch (state)
  {
  case STATE::FOLLOWING:
    doFollowingRoutine();
    break;

  case STATE::EXAMING:
    doExamingRoutine();
    break;

  case STATE::ALIGNING:
    doAligningRoutine();
    break;

  case STATE::TURNING:
    doTurningRoutine();
    break;

  case STATE::RECOVERING:
    doRecoveringRoutine();
    break;
  
  case STATE::STOPPED:
  case STATE::UNKNOWN:
  default:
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