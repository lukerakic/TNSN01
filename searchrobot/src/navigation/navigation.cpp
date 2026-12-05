#include "navigation.h"
#include "../sensor/linesensor.h"
#include "../drive/drive.h"
#include "../servo/servos.h"
#include "../utils/state.h"
#include "../utils/debug.h"
#include "cell.h"
#include "maze_data.h"
#include <Arduino.h>

#define NAVIGATION_STRATEGY_CHOICE (NAVIGATION_STRATEGY::ROUTE)

#define AXEL_LENGTH_MM 178.0f //placeholdervalue  
#define SENSOR_TO_AXEL_LENGTH_MM 68.0f
#define ALIGNING_DISTANCE_MM (SENSOR_TO_AXEL_LENGTH_MM - LINESENSOR_CAPTURE_DISTANCE_PAST_JUNCTION_CENTER_MM)
static_assert(ALIGNING_DISTANCE_MM > 0);
#define DISTANCE_BETWEEN_CELL_CENTERS 300.0f

#define TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES 30.0f
#define TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES 45.0f
#define TURNING_LINE_CENTERED_MAX_ERROR 0.25f

#define FOLLOWING_SPEED_MM_PER_SECOND 200.0f
#define EXAMING_SPEED_MM_PER_SECOND 50.0f
#define TURNING_SPEED_MM_PER_SECOND 150.0f
#define ALIGNING_SPEED_MM_PER_SECOND 50.0f

//LOCALIZATION:
static Coordinate currentCoordinate = START_CELL_COORDINATE;
static DIRECTIONS currentHeading = DIRECTIONS::WEST;
static uint8_t routeIndex = 0;

static float averageOdmetryAtLastCapture = 0.0f;

//TURNING:
static float currentAngleOffsetFromAnchorDirection = 0.0f;
static Odometry lastOdometryForAngleCalculation = {0.0, 0.0};
static TURN_ACTION plannedTurnAction = TURN_ACTION::STRAIGHT;

//ALIGNING:
static float targetOdometryWhereAligned = 0.0f;

// 🚧🟢 === NEW BLIND LOGIC START === 🟢🚧
//BLIND TRAVERSAL:
static float blindStartOdometry = 0.0f;
static bool isBlindTurn = false;
// 🚧🔴 === NEW BLIND LOGIC END === 🔴🚧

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
      linesensorArmDetector();
      // 🚧🟢 === NEW BLIND LOGIC START === 🟢🚧
      isBlindTurn = false;
      // 🚧🔴 === NEW BLIND LOGIC END === 🔴🚧
      break;
    
    case STATE::EXAMING:
      break;
    
    case STATE::ALIGNING:
      targetOdometryWhereAligned = driveGetAverageOdemetry() + ALIGNING_DISTANCE_MM;
      break;
    
    case STATE::TURNING:
      linesensorDisarmDetector();
      currentAngleOffsetFromAnchorDirection = 0.0f;
      lastOdometryForAngleCalculation = driveGetOdometry();
      break;

    // 🚧🟢 === NEW BLIND LOGIC START === 🟢🚧
    case STATE::BLIND_TRAVERSAL:
      linesensorDisarmDetector();
      blindStartOdometry = driveGetAverageOdemetry();
      break;
    // 🚧🔴 === NEW BLIND LOGIC END === 🔴🚧

    case STATE::GRABBING:
      linesensorDisarmDetector();
      servosStartGrabAndLift();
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
      Serial.print(routeIndex);
      Serial.print(F(" DIRECTION AT INDEX: "));
      if (routeIndex < ROUTE_FOR_STRATEGY_MAP_LEN) {
        Serial.print((int) ROUTE_FOR_STRATEGY_MAP[routeIndex]);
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
  routeIndex = 0;
  averageOdmetryAtLastCapture = driveGetAverageOdemetry();

  currentAngleOffsetFromAnchorDirection = 0.0f;
  lastOdometryForAngleCalculation = driveGetOdometry();
  plannedTurnAction = TURN_ACTION::STRAIGHT;

  targetOdometryWhereAligned = driveGetAverageOdemetry();

  // 🚧🟢 === NEW BLIND LOGIC START === 🟢🚧
  blindStartOdometry = 0.0f;
  isBlindTurn = false;
  // 🚧🔴 === NEW BLIND LOGIC END === 🔴🚧

  stopReason = nullptr;
  lastCapturedLineFeature = LINE_FEATURE::UNKNOWN;

  linesensorStart();

  navigationTransitionToState(STATE::FOLLOWING);
}
 
static void doFollowingRoutine() {
  DETECTOR_PHASE lineSensorDetectorPhase = linesensorGetDetectorPhase();
  if (lineSensorDetectorPhase == DETECTOR_PHASE::RECORDING || lineSensorDetectorPhase == DETECTOR_PHASE::CAPTURED){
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
  
  if ( clampedControlSignal > 0){ //GO LEFT -> left wheel is inner and right is outer
    float leftTargetSpeed = FOLLOWING_SPEED_MM_PER_SECOND * (1 - absClampedControlSignal);
    float rightTargetSpeed = FOLLOWING_SPEED_MM_PER_SECOND;
    driveSetTargetMotorSpeed(leftTargetSpeed, rightTargetSpeed);
  } else { //GO RIGHT -> left wheel is outer and right is inner
    float leftTargetSpeed = FOLLOWING_SPEED_MM_PER_SECOND;
    float rightTargetSpeed = FOLLOWING_SPEED_MM_PER_SECOND * (1 - absClampedControlSignal);
    driveSetTargetMotorSpeed(leftTargetSpeed, rightTargetSpeed);
  }
}

TURN_ACTION getDesiredTurnFromExplorationRoute(){
  DIRECTIONS desiredDirection = ROUTE_FOR_STRATEGY_MAP[routeIndex];
  TURN_ACTION desiredTurnAction = relativeTurn(currentHeading,desiredDirection);
  return desiredTurnAction;
}

static bool lineFeatureAllowsTurnAction(LINE_FEATURE feature, TURN_ACTION turnAction){
  switch (feature)
  {
  case LINE_FEATURE::LEFT_TURN:
    return turnAction == TURN_ACTION::LEFT || turnAction == TURN_ACTION::AROUND;

  case LINE_FEATURE::RIGHT_TURN:
    return turnAction == TURN_ACTION::RIGHT || turnAction == TURN_ACTION::AROUND;

  case LINE_FEATURE::LEFT_T:
    return turnAction == TURN_ACTION::LEFT || turnAction == TURN_ACTION::STRAIGHT || turnAction == TURN_ACTION::AROUND;

  case LINE_FEATURE::RIGHT_T:
    return turnAction == TURN_ACTION::STRAIGHT || turnAction == TURN_ACTION::RIGHT || turnAction == TURN_ACTION::AROUND;

  case LINE_FEATURE::STRAIGHT_T:
    return turnAction == TURN_ACTION::LEFT || turnAction == TURN_ACTION::RIGHT || turnAction == TURN_ACTION::AROUND;

  case LINE_FEATURE::CROSSING:
    return turnAction == TURN_ACTION::LEFT || turnAction == TURN_ACTION::STRAIGHT || turnAction == TURN_ACTION::RIGHT || turnAction == TURN_ACTION::AROUND;

  case LINE_FEATURE::LINE_END:
    return turnAction == TURN_ACTION::AROUND;

  case LINE_FEATURE::LINE:
  case LINE_FEATURE::MISSING:
  case LINE_FEATURE::UNKNOWN:
  default:
    return false;
  }
}

static void planActionsFromFeatureWithStrategyRoute(LINE_FEATURE feature){
  /* //TEMP:
  static const TURN_ACTION ROUTE_FOR_STRATEGY_ROUTE[] = {
    TURN_ACTION::STRAIGHT,
    TURN_ACTION::RIGHT,
    TURN_ACTION::LEFT,
    TURN_ACTION::LEFT,
    TURN_ACTION::STRAIGHT,
    TURN_ACTION::LEFT,
    TURN_ACTION::RIGHT,
    TURN_ACTION::LEFT,
    TURN_ACTION::LEFT,
    TURN_ACTION::RIGHT,
    TURN_ACTION::LEFT,
    TURN_ACTION::LEFT
  };
  const uint16_t ROUTE_FOR_STRATEGY_ROUTE_LEN = sizeof(ROUTE_FOR_STRATEGY_ROUTE) / sizeof(ROUTE_FOR_STRATEGY_ROUTE[0]); */

  if (routeIndex >= ROUTE_FOR_STRATEGY_ROUTE_LEN){
    stopReason = F("end of route");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  TURN_ACTION desiredTurnFromRoute = ROUTE_FOR_STRATEGY_ROUTE[routeIndex];

  if (!lineFeatureAllowsTurnAction(feature, desiredTurnFromRoute)){
    stopReason = F("route turn not possible at feature");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  plannedTurnAction = desiredTurnFromRoute;
  routeIndex++;
}

static void planActionsFromFeatureWithStrategyRandom(LINE_FEATURE feature){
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

static void planActionsFromFeatureWithStrategyMap(LINE_FEATURE feature){
  uint8_t cellsMoved = round((driveGetAverageOdemetry() - averageOdmetryAtLastCapture) / DISTANCE_BETWEEN_CELL_CENTERS);

  if (cellsMoved == 0) {
    stopReason = F("cellsMoved == 0");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  } else if (cellsMoved + routeIndex > ROUTE_FOR_STRATEGY_MAP_LEN){
    stopReason = F("cellsMoved + routeIndex > ROUTE_FOR_STRATEGY_MAP_LEN");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  bool explorationRouteSaysToGoStraightForCellsMoved = true;
  for(int i = routeIndex; i < routeIndex + cellsMoved ; i++){
    explorationRouteSaysToGoStraightForCellsMoved = explorationRouteSaysToGoStraightForCellsMoved && (currentHeading == ROUTE_FOR_STRATEGY_MAP[i]);
  }
  if (!explorationRouteSaysToGoStraightForCellsMoved){
    stopReason = F("!explorationRouteSaysToGoStraightForCellsMoved");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return; 
  }

  for(int i = 0; i < cellsMoved; i++){
    currentCoordinate = neighborCoordinate(currentCoordinate, currentHeading);
  }
  routeIndex += cellsMoved;
  
  if (routeIndex == ROUTE_FOR_STRATEGY_MAP_LEN){
    stopReason = F("routeIndex == ROUTE_FOR_STRATEGY_MAP_LEN");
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
  if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::MAP) {
    planActionsFromFeatureWithStrategyMap(feature);
  } else if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::RANDOM){
    planActionsFromFeatureWithStrategyRandom(feature);
  } else if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::ROUTE){
    planActionsFromFeatureWithStrategyRoute(feature);
  }
}

// 🚧🟢 === NEW BLIND LOGIC START === 🟢🚧
static bool tryHandleBlindCellEntry() {
  if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::MAP) {
    int rawCells = (int)round((driveGetAverageOdemetry() - averageOdmetryAtLastCapture) / DISTANCE_BETWEEN_CELL_CENTERS);
    uint8_t cellsMoved = (uint8_t)(rawCells < 1 ? 1 : rawCells);

    Coordinate destCoord = currentCoordinate;
    for (uint8_t i = 0; i < cellsMoved; i++) {
      if (neighborIndex(destCoord, currentHeading) < 0) {
        return false;
      }
      destCoord = neighborCoordinate(destCoord, currentHeading);
    }
    if (cellAt(destCoord).lines() != 0) {
      return false;
    }

    if (cellsMoved + routeIndex > ROUTE_FOR_STRATEGY_MAP_LEN) {
      stopReason = F("cellsMoved + routeIndex > ROUTE_FOR_STRATEGY_MAP_LEN");
      plannedTurnAction = TURN_ACTION::UNKNOWN;
      navigationTransitionToState(STATE::STOPPED);
      return true;
    }
    for (uint8_t i = routeIndex; i < routeIndex + cellsMoved; i++) {
      if (currentHeading != ROUTE_FOR_STRATEGY_MAP[i]) {
        stopReason = F("!explorationRouteSaysToGoStraightForCellsMoved");
        plannedTurnAction = TURN_ACTION::UNKNOWN;
        navigationTransitionToState(STATE::STOPPED);
        return true;
      }
    }

    currentCoordinate = destCoord;
    routeIndex += cellsMoved;
    if (routeIndex == ROUTE_FOR_STRATEGY_MAP_LEN) {
      stopReason = F("routeIndex == ROUTE_FOR_STRATEGY_MAP_LEN");
      plannedTurnAction = TURN_ACTION::UNKNOWN;
      navigationTransitionToState(STATE::STOPPED);
      return true;
    }

    plannedTurnAction = getDesiredTurnFromExplorationRoute();
    navigationTransitionToState(STATE::BLIND_TRAVERSAL);
    return true;
  }

  if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::ROUTE) {
    if (routeIndex >= ROUTE_FOR_STRATEGY_ROUTE_LEN || ROUTE_FOR_STRATEGY_ROUTE[routeIndex] == TURN_ACTION::AROUND) {
      return false;
    }
    plannedTurnAction = ROUTE_FOR_STRATEGY_ROUTE[routeIndex++];
    navigationTransitionToState(STATE::BLIND_TRAVERSAL);
    return true;
  }

  return false;
}
// 🚧🔴 === NEW BLIND LOGIC END === 🔴🚧

static void doExamingRoutine(){
  DETECTOR_PHASE lineSensorDetectorPhase = linesensorGetDetectorPhase();
  if (lineSensorDetectorPhase == DETECTOR_PHASE::RECORDING){
    driveSetTargetMotorSpeed(EXAMING_SPEED_MM_PER_SECOND, EXAMING_SPEED_MM_PER_SECOND); //go same direction as before.
    return; //just wait until got captured
  }

  if (lineSensorDetectorPhase == DETECTOR_PHASE::CAPTURED){
    LINE_FEATURE capturedLineFeature = linesensorConsumeLineFeature();
    lastCapturedLineFeature = capturedLineFeature;
    if (capturedLineFeature == LINE_FEATURE::UNKNOWN){
      stopReason = F("detector overflow, feature too long");
      navigationTransitionToState(STATE::STOPPED);
      return;
    } else if(capturedLineFeature == LINE_FEATURE::LINE){
      navigationTransitionToState(STATE::FOLLOWING);
      return;
    // 🚧🟢 === NEW BLIND LOGIC START === 🟢🚧
    } else if (capturedLineFeature == LINE_FEATURE::LINE_END && tryHandleBlindCellEntry()) {
      return;
    }
    // 🚧🔴 === NEW BLIND LOGIC END === 🔴🚧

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
  driveSetTargetMotorSpeed(ALIGNING_SPEED_MM_PER_SECOND,ALIGNING_SPEED_MM_PER_SECOND);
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

  // 🚧🟢 === NEW BLIND LOGIC START === 🟢🚧
  if (isBlindTurn) {
    if (turnedAngleInTurnDirection >= targetAngleMagnitude) {
      currentHeading = newHeadingAfterAppliedTurnAction(currentHeading, plannedTurnAction);
      averageOdmetryAtLastCapture = driveGetAverageOdemetry() - ALIGNING_DISTANCE_MM;
      isBlindTurn = false;
      plannedTurnAction = TURN_ACTION::STRAIGHT;
      navigationTransitionToState(STATE::BLIND_TRAVERSAL);
      return;
    }
    driveSetTargetMotorSpeed(-targetAngleSign * TURNING_SPEED_MM_PER_SECOND, targetAngleSign * TURNING_SPEED_MM_PER_SECOND);
    return;
  }
  // 🚧🔴 === NEW BLIND LOGIC END === 🔴🚧

  bool hasPassedMinimumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude - TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES;
  bool hasPassedMaximumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude + TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES;
  bool isLineCentered = linesensorCenterIsDark() && fabs(linesensorGetError()) < TURNING_LINE_CENTERED_MAX_ERROR;

  if(DEBUG){
    Serial.print(F("angle:"));
    Serial.print(currentAngleOffsetFromAnchorDirection);
    Serial.print(F("  hasPassedMinimumAngle: "));
    Serial.print(hasPassedMinimumAngle);
    Serial.print(F("  hasPassedMaximumAngle: "));
    Serial.print(hasPassedMaximumAngle);
    Serial.print(F("  isLineCentered"));
    Serial.println(isLineCentered);
  }


  if (hasPassedMaximumAngle){
    stopReason = F("turn passed max angle without finding line");
    navigationTransitionToState(STATE::STOPPED);
    return;
  }
  
  if (hasPassedMinimumAngle && isLineCentered){
    currentHeading = newHeadingAfterAppliedTurnAction(currentHeading, plannedTurnAction);
    averageOdmetryAtLastCapture = driveGetAverageOdemetry() - ALIGNING_DISTANCE_MM;
    navigationTransitionToState(STATE::FOLLOWING);
    return;
  }

  driveSetTargetMotorSpeed(-targetAngleSign * TURNING_SPEED_MM_PER_SECOND, targetAngleSign * TURNING_SPEED_MM_PER_SECOND);
}

// 🚧🟢 === NEW BLIND LOGIC START === 🟢🚧
static void doBlindTraversalRoutine() {
  float traveled = driveGetAverageOdemetry() - blindStartOdometry;

  // Safety cutoff in case the robot misses the exit line
  if (traveled > DISTANCE_BETWEEN_CELL_CENTERS * 1.5f) {
    stopReason = F("blind traversal exceeded max distance without finding line");
    navigationTransitionToState(STATE::STOPPED);
    return;
  }

  // Case 1: Need to turn inside the blind cell -> drive to cell center (~182 mm past LINE_END capture), then turn
  if (plannedTurnAction != TURN_ACTION::STRAIGHT) {
    float distanceToBlindCenter = (DISTANCE_BETWEEN_CELL_CENTERS * 0.5f) + SENSOR_TO_AXEL_LENGTH_MM - 30.0f;
    if (traveled >= distanceToBlindCenter) {
      isBlindTurn = true;
      navigationTransitionToState(STATE::TURNING);
      return;
    }
  } else if (linesensorAnyIsDark()) {
    // Case 2: Driving straight through or exiting after a blind turn -> resume line following on contact
    averageOdmetryAtLastCapture = driveGetAverageOdemetry() - (DISTANCE_BETWEEN_CELL_CENTERS * 0.5f) - ALIGNING_DISTANCE_MM;
    navigationTransitionToState(STATE::FOLLOWING);
    return;
  }

  driveSetTargetMotorSpeed(TURNING_SPEED_MM_PER_SECOND, TURNING_SPEED_MM_PER_SECOND);
}
// 🚧🔴 === NEW BLIND LOGIC END === 🔴🚧

static void doRecoveringRoutine(){
  stopReason = F("lost the line, went to recovering state");
  navigationTransitionToState(STATE::STOPPED);
  //keep turning in some way to see if the line is seen again.
}

void navigationStartGrabbing(){
  navigationTransitionToState(STATE::GRABBING);
}

static void doGrabbingRoutine(){
  //the drive routine keeps the robot stopped in this state
  doServosGrabAndLiftRoutine();
  if (servosIsGrabAndLiftDone()){
    stopReason = F("grab and lift done");
    navigationTransitionToState(STATE::STOPPED);
  }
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

  // 🚧🟢 === NEW BLIND LOGIC START === 🟢🚧
  case STATE::BLIND_TRAVERSAL:
    doBlindTraversalRoutine();
    break;
  // 🚧🔴 === NEW BLIND LOGIC END === 🔴🚧

  case STATE::RECOVERING:
    doRecoveringRoutine();
    break;

  case STATE::GRABBING:
    doGrabbingRoutine();
    break;
  
  case STATE::STOPPED:
  case STATE::UNKNOWN:
  default:
    doDefaultRoutine();
    break;
  }
}
