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

#define NAVIGATION_STRATEGY_CHOICE (NAVIGATION_STRATEGY::MAP)

#define AXEL_LENGTH_MM 178.0f // placeholdervalue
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

// APPROACHING: stop as soon as an object is seen, let the robot come to rest, then grab.
// The robot rolls on after stopping, so it ends up closer than this. Raise the start
// distance if the cylinder ends up too far back in the claw, lower it if not far enough.
#define APPROACHING_START_DISTANCE_MM 120.0f    // FOLLOWING -> APPROACHING (averaged ultrasonic distance)
#define APPROACHING_LOST_DISTANCE_MM 150.0f     // APPROACHING -> FOLLOWING, object went away
#define APPROACHING_STILL_MILLI_SECONDS 150     // no encoder movement this long = robot has stopped
#define APPROACHING_MAX_WAIT_MILLI_SECONDS 1500 // grab anyway if it hasn't come to rest by then
static_assert(APPROACHING_LOST_DISTANCE_MM > APPROACHING_START_DISTANCE_MM);

// GRABBING:
#define CYLINDERS_TO_COLLECT 3 // GRABBING -> EXITING once this many are picked up
static uint8_t cylindersPickedUp = 0;

// LOCALIZATION:
static Coordinate currentCoordinate = START_CELL_COORDINATE;
static DIRECTIONS currentHeading = DIRECTIONS::WEST;
static uint8_t routeIndex = 0;

static float averageOdmetryAtLastCapture = 0.0f;
static uint8_t cellsMovedSinceLastCapture = 0; // cells already counted by navigationTrackCellOnStraight()

// TURNING:
static float currentAngleOffsetFromAnchorDirection = 0.0f;
static Odometry lastOdometryForAngleCalculation = {0.0, 0.0};
static TURN_ACTION plannedTurnAction = TURN_ACTION::STRAIGHT;

// TURNING diagnostics:
#define TURNING_DEBUG_PRINT_INTERVAL_MILLI_SECONDS 250 // turn status line, only with DEBUG
#define TURNING_STALL_WARNING_MILLI_SECONDS 1000       // no wheel movement this long while turning -> warning
static Odometry turningStartOdometry = {0.0, 0.0};
static unsigned long turningLastMovementTimeInMilliSeconds = 0;
static unsigned long turningLastDebugPrintTimeInMilliSeconds = 0;
static bool turningStallReported = false;

// ALIGNING:
static float targetOdometryWhereAligned = 0.0f;

// APPROACHING:
static float approachingStartAverageOdometry = 0.0f;
static float approachingLastAverageOdometry = 0.0f;
static unsigned long approachingLastMovementTimeInMilliSeconds = 0;

// UTILS:
static unsigned long stateEntryTimeInMilliSeconds = 0;
static const __FlashStringHelper *stopReason = nullptr;
static LINE_FEATURE lastCapturedLineFeature = LINE_FEATURE::UNKNOWN;

static void navigationTransitionToState(STATE state)
{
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
    turningStartOdometry = lastOdometryForAngleCalculation;
    turningLastMovementTimeInMilliSeconds = millis();
    turningLastDebugPrintTimeInMilliSeconds = 0;
    turningStallReported = false;
    Serial.print(F("TURNING start: action:"));
    Serial.print((int)plannedTurnAction);
    Serial.print(F(",targetDeg:"));
    Serial.print(turnActionToAngle(plannedTurnAction));
    Serial.print(F(",heading:"));
    Serial.print((int)currentHeading);
    Serial.print(F(",lastFeature:"));
    Serial.println(lineFeatureToString(lastCapturedLineFeature));
    break;

  case STATE::APPROACHING:
    linesensorDisarmDetector();
    approachingStartAverageOdometry = driveGetAverageOdemetry();
    approachingLastAverageOdometry = approachingStartAverageOdometry;
    approachingLastMovementTimeInMilliSeconds = millis();
    Serial.print(F("Object detected at "));
    Serial.print(ultrasonicGetDistanceMilliMeter(), 0);
    Serial.println(F(" mm, stopping"));
    break;

  case STATE::GRABBING:
    linesensorDisarmDetector();
    ultrasonicSetEnabled(false); // the arm goes down in front of the sensor while grabbing
    servosStartGrabAndLift();
    break;

  case STATE::EXITING:
    linesensorDisarmDetector();
    Serial.println(F("All cylinders picked up, exiting"));
    break;

  case STATE::STOPPED:
    if (stopReason == nullptr)
      stopReason = F("no reason");
    Serial.print(F("STOP_REASON: "));
    Serial.print(stopReason);
    Serial.print(F(" COORD: row="));
    Serial.print(currentCoordinate.row);
    Serial.print(F(" col="));
    Serial.print(currentCoordinate.col);
    Serial.print(F(" HEADING: "));
    Serial.print((int)currentHeading);
    Serial.print(F(" INDEX: "));
    Serial.print(routeIndex);
    Serial.print(F(" DIRECTION AT INDEX: "));
    if (routeIndex < ROUTE_FOR_STRATEGY_MAP_LEN)
    {
      Serial.print((int)ROUTE_FOR_STRATEGY_MAP[routeIndex]);
    }
    else
    {
      Serial.print(F("end"));
    }
    Serial.print(F(" LAST_LINE_FEATURE: "));
    Serial.print((int)lastCapturedLineFeature);
    Serial.print(F(" PLANNED_TURN_ACTION: "));
    Serial.println((int)plannedTurnAction);
    break;

  case STATE::RECOVERING:
  case STATE::UNKNOWN:
  default:
    break;
  }
}

void navigationStart()
{
  currentCoordinate = START_CELL_COORDINATE;
  currentHeading = DIRECTIONS::WEST;
  routeIndex = 0;
  averageOdmetryAtLastCapture = driveGetAverageOdemetry();
  cellsMovedSinceLastCapture = 0;

  currentAngleOffsetFromAnchorDirection = 0.0f;
  lastOdometryForAngleCalculation = driveGetOdometry();
  plannedTurnAction = TURN_ACTION::STRAIGHT;

  targetOdometryWhereAligned = driveGetAverageOdemetry();

  stopReason = nullptr;
  lastCapturedLineFeature = LINE_FEATURE::UNKNOWN;
  cylindersPickedUp = 0;
  ultrasonicSetEnabled(true); // in case the last run was stopped in the middle of a grab

  linesensorStart();

  navigationTransitionToState(STATE::FOLLOWING);
}

static void navigationFollowLineAtSpeed(float speed)
{
  float controlSignal = linesensorGetControlSignal();
  float clampedControlSignal = constrain(controlSignal, -1.0, 1.0);
  float absClampedControlSignal = fabs(clampedControlSignal);

  if (clampedControlSignal > 0)
  { // GO LEFT -> left wheel is inner and right is outer
    float leftTargetSpeed = speed * (1 - absClampedControlSignal);
    float rightTargetSpeed = speed;
    driveSetTargetMotorSpeed(leftTargetSpeed, rightTargetSpeed);
  }
  else
  { // GO RIGHT -> left wheel is outer and right is inner
    float leftTargetSpeed = speed;
    float rightTargetSpeed = speed * (1 - absClampedControlSignal);
    driveSetTargetMotorSpeed(leftTargetSpeed, rightTargetSpeed);
  }
}

static bool navigationObjectIsWithin(float distanceMilliMeter)
{
  return ultrasonicIsObjectInRange() && ultrasonicGetDistanceMilliMeter() < distanceMilliMeter;
}

static void doFollowingRoutine()
{
  if (navigationObjectIsWithin(APPROACHING_START_DISTANCE_MM))
  {
    navigationTransitionToState(STATE::APPROACHING);
    return;
  }

  DETECTOR_PHASE lineSensorDetectorPhase = linesensorGetDetectorPhase();
  if (lineSensorDetectorPhase == DETECTOR_PHASE::RECORDING || lineSensorDetectorPhase == DETECTOR_PHASE::CAPTURED)
  {
    navigationTransitionToState(STATE::EXAMING);
    return;
  }
  if (!linesensorIsLineVisable())
  {
    navigationTransitionToState(STATE::RECOVERING);
    return;
  }

  navigationFollowLineAtSpeed(FOLLOWING_SPEED_MM_PER_SECOND);
}

TURN_ACTION getDesiredTurnFromExplorationRoute()
{
  DIRECTIONS desiredDirection = ROUTE_FOR_STRATEGY_MAP[routeIndex];
  TURN_ACTION desiredTurnAction = relativeTurn(currentHeading, desiredDirection);
  return desiredTurnAction;
}

static bool lineFeatureAllowsTurnAction(LINE_FEATURE feature, TURN_ACTION turnAction)
{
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

static void planActionsFromFeatureWithStrategyRoute(LINE_FEATURE feature)
{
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

  if (routeIndex >= ROUTE_FOR_STRATEGY_ROUTE_LEN)
  {
    stopReason = F("end of route");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  TURN_ACTION desiredTurnFromRoute = ROUTE_FOR_STRATEGY_ROUTE[routeIndex];

  if (!lineFeatureAllowsTurnAction(feature, desiredTurnFromRoute))
  {
    stopReason = F("route turn not possible at feature");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  plannedTurnAction = desiredTurnFromRoute;
  routeIndex++;
}

static void planActionsFromFeatureWithStrategyRandom(LINE_FEATURE feature)
{
  const TURN_ACTION allTurnActions[] = {TURN_ACTION::STRAIGHT, TURN_ACTION::LEFT, TURN_ACTION::RIGHT, TURN_ACTION::AROUND};
  TURN_ACTION allowedTurnActions[4];
  uint8_t numberOfAllowedTurnActions = 0;

  for (uint8_t i = 0; i < 4; i++)
  {
    if (lineFeatureAllowsTurnAction(feature, allTurnActions[i]))
    {
      allowedTurnActions[numberOfAllowedTurnActions] = allTurnActions[i];
      numberOfAllowedTurnActions++;
    }
  }

  if (numberOfAllowedTurnActions == 0)
  {
    stopReason = F("feature allows no turn action");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  plannedTurnAction = allowedTurnActions[random(numberOfAllowedTurnActions)];
}

// Cells between the last capture and here. The capture is at a cell center, so the robot
// is in the next cell from half a cell (150 mm) on, then every 300 mm after that.
static uint8_t navigationCellsSinceLastCapture()
{
  float distanceSinceLastCapture = driveGetAverageOdemetry() - averageOdmetryAtLastCapture;
  return (distanceSinceLastCapture > 0) ? (uint8_t)round(distanceSinceLastCapture / DISTANCE_BETWEEN_CELL_CENTERS) : 0;
}

static void navigationPrintCell(const __FlashStringHelper *event)
{
  if (!DEBUG)
    return;
  Serial.print(F("CELL: row="));
  Serial.print(currentCoordinate.row);
  Serial.print(F(" col="));
  Serial.print(currentCoordinate.col);
  Serial.print(F(" heading="));
  Serial.print(directionToString(currentHeading));
  Serial.print(F(" distMm="));
  Serial.print(driveGetAverageOdemetry() - averageOdmetryAtLastCapture, 0);
  Serial.print(F(" at="));
  Serial.println(event);
}

// Called every loop: moves one cell along currentHeading each time the robot crosses
// into the next cell, so currentCoordinate is right between junctions too.
static void navigationTrackCellOnStraight()
{
  uint8_t cellsSinceLastCapture = navigationCellsSinceLastCapture();
  while (cellsMovedSinceLastCapture < cellsSinceLastCapture)
  {
    cellsMovedSinceLastCapture++;
    Coordinate next = neighborCoordinate(currentCoordinate, currentHeading);
    if (next.row >= MAZE_ROWS || next.col >= MAZE_COLS) // uint8_t, so -1 wraps to 255
    {
      if (DEBUG)
        Serial.println(F("CELL: would leave the maze, kept at the edge"));
      continue;
    }
    currentCoordinate = next;
    navigationPrintCell(F("straight"));
  }
}

// At a capture: catch up on any cell not counted yet (normally none), then print.
static void navigationUpdateCurrentCoordinate(LINE_FEATURE feature)
{
  navigationTrackCellOnStraight();
  navigationPrintCell(lineFeatureToString(feature));
}

// Same turns as the ROUTE strategy (ROUTE_FOR_STRATEGY_ROUTE), plus tracking of currentCoordinate.
static void planActionsFromFeatureWithStrategyMap(LINE_FEATURE feature)
{
  navigationUpdateCurrentCoordinate(feature);

  // ----- copy of planActionsFromFeatureWithStrategyRoute -----
  if (routeIndex >= ROUTE_FOR_STRATEGY_ROUTE_LEN)
  {
    stopReason = F("end of route");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  TURN_ACTION desiredTurnFromRoute = ROUTE_FOR_STRATEGY_ROUTE[routeIndex];

  if (!lineFeatureAllowsTurnAction(feature, desiredTurnFromRoute))
  {
    stopReason = F("route turn not possible at feature");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }

  plannedTurnAction = desiredTurnFromRoute;
  routeIndex++;
}

void planActionsFromFeature(LINE_FEATURE feature)
{
  if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::MAP)
  {
    planActionsFromFeatureWithStrategyMap(feature);
  }
  else if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::RANDOM)
  {
    planActionsFromFeatureWithStrategyRandom(feature);
  }
  else if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::ROUTE)
  {
    planActionsFromFeatureWithStrategyRoute(feature);
  }
}

static void doExamingRoutine()
{
  DETECTOR_PHASE lineSensorDetectorPhase = linesensorGetDetectorPhase();
  if (lineSensorDetectorPhase == DETECTOR_PHASE::RECORDING)
  {
    driveSetTargetMotorSpeed(EXAMING_SPEED_MM_PER_SECOND, EXAMING_SPEED_MM_PER_SECOND); // go same direction as before.
    return;                                                                             // just wait until got captured
  }

  if (lineSensorDetectorPhase == DETECTOR_PHASE::CAPTURED)
  {
    LINE_FEATURE capturedLineFeature = linesensorConsumeLineFeature();
    lastCapturedLineFeature = capturedLineFeature;
    if (capturedLineFeature == LINE_FEATURE::UNKNOWN)
    {
      stopReason = F("detector overflow, feature too long");
      navigationTransitionToState(STATE::STOPPED);
      return;
    }
    else if (capturedLineFeature == LINE_FEATURE::LINE)
    {
      navigationTransitionToState(STATE::FOLLOWING);
      return;
    }

    planActionsFromFeature(capturedLineFeature);
    averageOdmetryAtLastCapture = driveGetAverageOdemetry();
    cellsMovedSinceLastCapture = 0;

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

static void doAligningRoutine()
{
  driveSetTargetMotorSpeed(ALIGNING_SPEED_MM_PER_SECOND, ALIGNING_SPEED_MM_PER_SECOND);
  float leftUntilAligned = targetOdometryWhereAligned - driveGetAverageOdemetry();
  if (leftUntilAligned < 0)
  {
    navigationTransitionToState(STATE::TURNING);
  }
}

static void doTurningRoutine()
{
  Odometry currentOdometry = driveGetOdometry();
  float leftWheelDiffrence = currentOdometry.leftMotorDistanceMilliMeter - lastOdometryForAngleCalculation.leftMotorDistanceMilliMeter;
  float rightWheelDiffrence = currentOdometry.rightMotorDistanceMilliMeter - lastOdometryForAngleCalculation.rightMotorDistanceMilliMeter;
  lastOdometryForAngleCalculation = currentOdometry;
  if (leftWheelDiffrence != 0 || rightWheelDiffrence != 0)
    turningLastMovementTimeInMilliSeconds = millis();

  float angleDiffrence = (rightWheelDiffrence - leftWheelDiffrence) * 180 / (PI * AXEL_LENGTH_MM);

  currentAngleOffsetFromAnchorDirection += angleDiffrence;
  float targetAngle = turnActionToAngle(plannedTurnAction);
  int8_t targetAngleSign = (plannedTurnAction == TURN_ACTION::LEFT || plannedTurnAction == TURN_ACTION::AROUND ? +1 : -1);

  float turnedAngleInTurnDirection = currentAngleOffsetFromAnchorDirection * targetAngleSign;
  float targetAngleMagnitude = fabs(targetAngle);
  bool hasPassedMinimumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude - TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES;
  bool hasPassedMaximumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude + TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES;
  bool isLineCentered = linesensorCenterIsDark() && fabs(linesensorGetError()) < TURNING_LINE_CENTERED_MAX_ERROR;

  unsigned long now = millis();
  if (DEBUG && now - turningLastDebugPrintTimeInMilliSeconds >= TURNING_DEBUG_PRINT_INTERVAL_MILLI_SECONDS)
  {
    turningLastDebugPrintTimeInMilliSeconds = now;
    Serial.print(F("turn ms:"));
    Serial.print(now - stateEntryTimeInMilliSeconds);
    Serial.print(F(",angle:"));
    Serial.print(currentAngleOffsetFromAnchorDirection);
    Serial.print(F(",need:"));
    Serial.print(targetAngleMagnitude - TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES);
    Serial.print(F(".."));
    Serial.print(targetAngleMagnitude + TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES);
    Serial.print(F(",minOk:"));
    Serial.print(hasPassedMinimumAngle);
    Serial.print(F(",centerDark:"));
    Serial.print(linesensorCenterIsDark());
    Serial.print(F(",err:"));
    Serial.print(linesensorGetError(), 2);
    Serial.print(F(",centered:"));
    Serial.print(isLineCentered);
    Serial.print(F(",dL:"));
    Serial.print(currentOdometry.leftMotorDistanceMilliMeter - turningStartOdometry.leftMotorDistanceMilliMeter);
    Serial.print(F(",dR:"));
    Serial.print(currentOdometry.rightMotorDistanceMilliMeter - turningStartOdometry.rightMotorDistanceMilliMeter);
    Serial.print(F(",stillMs:"));
    Serial.println(now - turningLastMovementTimeInMilliSeconds);
  }

  if (!turningStallReported && now - turningLastMovementTimeInMilliSeconds >= TURNING_STALL_WARNING_MILLI_SECONDS)
  {
    turningStallReported = true;
    Serial.print(F("TURNING STALL: wheels have not moved for "));
    Serial.print(TURNING_STALL_WARNING_MILLI_SECONDS);
    Serial.println(F(" ms while commanded to turn (check pwm in telemetry)"));
  }

  // if(DEBUG){
  //   Serial.print(F("angle:"));
  //   Serial.print(currentAngleOffsetFromAnchorDirection);
  //   Serial.print(F("  hasPassedMinimumAngle: "));
  //   Serial.print(hasPassedMinimumAngle);
  //   Serial.print(F("  hasPassedMaximumAngle: "));
  //   Serial.print(hasPassedMaximumAngle);
  //   Serial.print(F("  isLineCentered"));
  //   Serial.println(isLineCentered);
  // }

  if (hasPassedMaximumAngle)
  {
    stopReason = F("turn passed max angle without finding line");
    navigationTransitionToState(STATE::STOPPED);
    return;
  }

  if (hasPassedMinimumAngle && isLineCentered)
  {
    currentHeading = newHeadingAfterAppliedTurnAction(currentHeading, plannedTurnAction);
    navigationTransitionToState(STATE::FOLLOWING);
    return;
  }

  driveSetTargetMotorSpeed(-targetAngleSign * TURNING_SPEED_MM_PER_SECOND, targetAngleSign * TURNING_SPEED_MM_PER_SECOND);
}

static void doRecoveringRoutine()
{
  stopReason = F("lost the line, went to recovering state");
  navigationTransitionToState(STATE::STOPPED);
  // keep turning in some way to see if the line is seen again.
}

void navigationStartGrabbing()
{
  navigationTransitionToState(STATE::GRABBING);
}

static void doApproachingRoutine()
{
  if (!navigationObjectIsWithin(APPROACHING_LOST_DISTANCE_MM))
  {
    // object went away, carry on following the line as before
    navigationTransitionToState(STATE::FOLLOWING);
    return;
  }

  driveSetTargetMotorSpeed(0, 0);

  // wait until the encoders show the robot has stopped rolling
  float averageOdometry = driveGetAverageOdemetry();
  if (averageOdometry != approachingLastAverageOdometry)
  {
    approachingLastAverageOdometry = averageOdometry;
    approachingLastMovementTimeInMilliSeconds = millis();
  }
  bool hasStopped = millis() - approachingLastMovementTimeInMilliSeconds >= APPROACHING_STILL_MILLI_SECONDS;
  bool waitedTooLong = millis() - stateEntryTimeInMilliSeconds >= APPROACHING_MAX_WAIT_MILLI_SECONDS;
  if (!hasStopped && !waitedTooLong)
    return;

  Serial.print(F("Stopped at "));
  Serial.print(ultrasonicGetDistanceMilliMeter(), 0);
  Serial.print(F(" mm after rolling "));
  Serial.print(averageOdometry - approachingStartAverageOdometry, 0);
  Serial.println(hasStopped ? F(" mm, grabbing") : F(" mm, still moving but grabbing anyway"));
  navigationTransitionToState(STATE::GRABBING);
}

static void doGrabbingRoutine()
{
  // the drive routine keeps the robot stopped in this state
  doServosGrabAndLiftRoutine();
  if (!servosIsGrabAndLiftDone())
    return;

  // only counted once the whole grab and lift sequence has finished
  cylindersPickedUp++;
  ultrasonicSetEnabled(true); // arm is back up on top, look for objects again from scratch
  Serial.print(F("Cylinder picked up: "));
  Serial.print(cylindersPickedUp);
  Serial.print(F(" of "));
  Serial.println(CYLINDERS_TO_COLLECT);

  if (cylindersPickedUp >= CYLINDERS_TO_COLLECT)
  {
    navigationTransitionToState(STATE::EXITING);
  }
  else
  {
    navigationTransitionToState(STATE::FOLLOWING); // keep exploring
  }
}

static void doExitingRoutine()
{
  // placeholder: the drive routine keeps the robot stopped in this state
}

static void doDefaultRoutine()
{
  // maybe just stop?
}

void doNavigationRoutine(STATE state)
{
  navigationTrackCellOnStraight();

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

  case STATE::EXITING:
    doExitingRoutine();
    break;

  case STATE::STOPPED:
  case STATE::UNKNOWN:
  default:
    doDefaultRoutine();
    break;
  }
}