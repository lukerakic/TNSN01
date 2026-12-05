#include "navigation.h"
#include "../sensor/linesensor.h"
#include "../drive/drive.h"
#include "../servo/servos.h"
#include "../sensor/ultrasonic.h"
#include "../utils/state.h"
#include "../utils/debug.h"
#include "cell.h"
#include "maze_data.h"
#include <Arduino.h>

#define NAVIGATION_STRATEGY_CHOICE (NAVIGATION_STRATEGY::ROUTE)

#define AXEL_LENGTH_MM 152.0f //placeholdervalue  
#define SENSOR_TO_AXEL_LENGTH_MM 133.0f
#define ALIGNING_DISTANCE_MM (SENSOR_TO_AXEL_LENGTH_MM - LINESENSOR_CAPTURE_DISTANCE_PAST_JUNCTION_CENTER_MM)
static_assert(ALIGNING_DISTANCE_MM > 0);
#define DISTANCE_BETWEEN_CELL_CENTERS 300.0f

#define TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES 30.0f
#define TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES 45.0f
#define TURNING_LINE_CENTERED_MAX_ERROR 0.25f

#define FOLLOWING_SPEED_MM_PER_SECOND 200.0f
#define EXAMING_SPEED_MM_PER_SECOND 50.0f
#define TURNING_SPEED_MM_PER_SECOND 100.0f
#define ALIGNING_SPEED_MM_PER_SECOND 50.0f
#define APPROACHING_SPEED_MM_PER_SECOND 25.0f

//APPROACHING: averaged ultrasonic distances
#define APPROACHING_START_DISTANCE_MM 110.0f  //FOLLOWING -> APPROACHING
#define APPROACHING_GRAB_DISTANCE_MM 100.0f   //APPROACHING -> GRABBING
#define APPROACHING_LOST_DISTANCE_MM 150.0f   //APPROACHING -> STOPPED, object went away
#define APPROACHING_PAUSE_MILLI_SECONDS 300   //stand still before creeping
static_assert(APPROACHING_GRAB_DISTANCE_MM < APPROACHING_START_DISTANCE_MM);
static_assert(APPROACHING_LOST_DISTANCE_MM > APPROACHING_START_DISTANCE_MM);

// TEMP: bench testing without a line. 1 = ignore the line sensor and drive straight,
// using encoder distance to hold the heading. Must be removed before pushing.
#define TEMP_DRIVE_STRAIGHT 1 // TEMP
#define TEMP_STRAIGHT_SPEED_MM_PER_SECOND 50.0f // TEMP: slower than FOLLOWING_SPEED for the bench
#define TEMP_STRAIGHT_HEADING_KP 2.0f // TEMP: mm/s of speed difference per mm of wheel distance difference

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

#if TEMP_DRIVE_STRAIGHT // TEMP
static Odometry tempStraightStartOdometry = {0.0, 0.0}; // TEMP
#endif // TEMP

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

    case STATE::APPROACHING:
      linesensorDisarmDetector();
      Serial.print(F("Object at "));
      Serial.print(ultrasonicGetDistanceMilliMeter(), 0);
      Serial.println(F(" mm, approaching"));
      break;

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

  stopReason = nullptr;
  lastCapturedLineFeature = LINE_FEATURE::UNKNOWN;

  linesensorStart();

#if TEMP_DRIVE_STRAIGHT // TEMP
  tempStraightStartOdometry = driveGetOdometry(); // TEMP
#endif // TEMP

  navigationTransitionToState(STATE::FOLLOWING);
}

static void navigationFollowLineAtSpeed(float speed){
  float controlSignal = linesensorGetControlSignal();
  float clampedControlSignal = constrain(controlSignal,-1.0,1.0);
  float absClampedControlSignal = fabs(clampedControlSignal);
  
  if ( clampedControlSignal > 0){ //GO LEFT -> left wheel is inner and right is outer
    float leftTargetSpeed = speed * (1 - absClampedControlSignal);
    float rightTargetSpeed = speed;
    driveSetTargetMotorSpeed(leftTargetSpeed, rightTargetSpeed);
  } else { //GO RIGHT -> left wheel is outer and right is inner
    float leftTargetSpeed = speed;
    float rightTargetSpeed = speed * (1 - absClampedControlSignal);
    driveSetTargetMotorSpeed(leftTargetSpeed, rightTargetSpeed);
  }
}

#if TEMP_DRIVE_STRAIGHT // TEMP
// TEMP: keep both wheels at the same distance travelled since navigationStart().
static void tempDriveStraightAtSpeed(float speed){ // TEMP
  Odometry odometry = driveGetOdometry(); // TEMP
  float leftDistance = odometry.leftMotorDistanceMilliMeter - tempStraightStartOdometry.leftMotorDistanceMilliMeter; // TEMP
  float rightDistance = odometry.rightMotorDistanceMilliMeter - tempStraightStartOdometry.rightMotorDistanceMilliMeter; // TEMP
  float correction = constrain(TEMP_STRAIGHT_HEADING_KP * (leftDistance - rightDistance), -speed / 2, speed / 2); // TEMP
  driveSetTargetMotorSpeed(speed - correction, speed + correction); // TEMP: left ahead -> slow left, speed up right
} // TEMP
#endif // TEMP

static bool navigationObjectIsWithin(float distanceMilliMeter){
  return ultrasonicIsObjectInRange() && ultrasonicGetDistanceMilliMeter() < distanceMilliMeter;
}
 
static void doFollowingRoutine() {
  if (navigationObjectIsWithin(APPROACHING_START_DISTANCE_MM)){
    navigationTransitionToState(STATE::APPROACHING);
    return;
  }

#if TEMP_DRIVE_STRAIGHT // TEMP: no line sensor, no junctions, no lost line
  tempDriveStraightAtSpeed(TEMP_STRAIGHT_SPEED_MM_PER_SECOND); // TEMP
  return; // TEMP
#endif // TEMP

  DETECTOR_PHASE lineSensorDetectorPhase = linesensorGetDetectorPhase();
  if (lineSensorDetectorPhase == DETECTOR_PHASE::RECORDING || lineSensorDetectorPhase == DETECTOR_PHASE::CAPTURED){
    navigationTransitionToState(STATE::EXAMING);
    return;
  }
  if (!linesensorIsLineVisable()){
    navigationTransitionToState(STATE::RECOVERING);
    return;
  }

  navigationFollowLineAtSpeed(FOLLOWING_SPEED_MM_PER_SECOND);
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

static void planActionsFromFeatureWithStrategyRoute(LINE_FEATURE feature){
  //TEMP:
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
  const uint16_t ROUTE_FOR_STRATEGY_ROUTE_LEN = sizeof(ROUTE_FOR_STRATEGY_ROUTE) / sizeof(ROUTE_FOR_STRATEGY_ROUTE[0]);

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
  bool hasPassedMinimumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude - TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES;
  bool hasPassedMaximumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude + TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES;
  bool isLineCentered = linesensorCenterIsDark() && fabs(linesensorGetError()) < TURNING_LINE_CENTERED_MAX_ERROR;

  /* if(DEBUG){
    Serial.print(F("angle:"));
    Serial.print(currentAngleOffsetFromAnchorDirection);
    Serial.print(F("  hasPassedMinimumAngle: "));
    Serial.print(hasPassedMinimumAngle);
    Serial.print(F("  hasPassedMaximumAngle: "));
    Serial.print(hasPassedMaximumAngle);
    Serial.print(F("  isLineCentered"));
    Serial.println(isLineCentered);
  } */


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

  driveSetTargetMotorSpeed(-targetAngleSign * TURNING_SPEED_MM_PER_SECOND, targetAngleSign * TURNING_SPEED_MM_PER_SECOND);
}

static void doRecoveringRoutine(){
  stopReason = F("lost the line, went to recovering state");
  navigationTransitionToState(STATE::STOPPED);
  //keep turning in some way to see if the line is seen again.
}

void navigationStartGrabbing(){
  navigationTransitionToState(STATE::GRABBING);
}

static void doApproachingRoutine(){
  if (!navigationObjectIsWithin(APPROACHING_LOST_DISTANCE_MM)){
    stopReason = F("object lost while approaching");
    navigationTransitionToState(STATE::STOPPED);
    return;
  }

  if (millis() - stateEntryTimeInMilliSeconds < APPROACHING_PAUSE_MILLI_SECONDS){
    driveSetTargetMotorSpeed(0, 0);
    return;
  }

  if (navigationObjectIsWithin(APPROACHING_GRAB_DISTANCE_MM)){
    navigationTransitionToState(STATE::GRABBING);
    return;
  }

#if TEMP_DRIVE_STRAIGHT // TEMP
  tempDriveStraightAtSpeed(APPROACHING_SPEED_MM_PER_SECOND); // TEMP
  return; // TEMP
#endif // TEMP

  navigationFollowLineAtSpeed(APPROACHING_SPEED_MM_PER_SECOND);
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

  case STATE::RECOVERING:
    doRecoveringRoutine();
    break;

  case STATE::APPROACHING:
    doApproachingRoutine();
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