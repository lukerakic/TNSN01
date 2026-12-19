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
#define SENSOR_TO_AXEL_LENGTH_MM 53.0f
#define ALIGNING_DISTANCE_MM (SENSOR_TO_AXEL_LENGTH_MM - LINESENSOR_CAPTURE_DISTANCE_PAST_JUNCTION_CENTER_MM)
static_assert(ALIGNING_DISTANCE_MM > 0);
#define DISTANCE_BETWEEN_CELL_CENTERS 300.0f
#define DISTANCE_TO_BLIND_CELL_CENTER_MM ((DISTANCE_BETWEEN_CELL_CENTERS * 0.5f) + SENSOR_TO_AXEL_LENGTH_MM)

#define TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES 30.0f
#define TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES 45.0f
#define TURNING_LINE_CENTERED_MAX_ERROR 0.25f

#define FOLLOWING_SPEED_MM_PER_SECOND 300.0f
#define EXAMING_SPEED_MM_PER_SECOND 200.0f
#define TURNING_SPEED_MM_PER_SECOND 150.0f
#define ALIGNING_SPEED_MM_PER_SECOND 200.0f
#define BLIND_SPEED_MM_PER_SECOND 200.0f

// APPROACHING: stop as soon as an object is seen, let the robot come to rest, then grab.
// The robot rolls on after stopping, so it ends up closer than this. Raise the start
// distance if the cylinder ends up too far back in the claw, lower it if not far enough.
#define APPROACHING_START_DISTANCE_MM 140.0f    // FOLLOWING -> APPROACHING (averaged ultrasonic distance)
#define APPROACHING_LOST_DISTANCE_MM 150.0f     // APPROACHING -> FOLLOWING, object went away
#define APPROACHING_STILL_MILLI_SECONDS 150     // no encoder movement this long = robot has stopped
#define APPROACHING_MAX_WAIT_MILLI_SECONDS 1500 // grab anyway if it hasn't come to rest by then
static_assert(APPROACHING_LOST_DISTANCE_MM > APPROACHING_START_DISTANCE_MM);

// Wall check: in a cell with a wall ahead, objects are ignored from this far past the cell
// center (negative = before the center). The wall is 150 mm past the center, so it comes
// within APPROACHING_START_DISTANCE_MM around the center. Lower it if the wall still gets
// picked up, raise it if a cylinder in such a cell gets ignored.
#define WALL_CHECK_FROM_PAST_CELL_CENTER_MM -50.0f

// GRABBING:
#define CYLINDERS_TO_COLLECT 3 // GRABBING -> shortest-path exit once this many are picked up
static uint8_t cylindersPickedUp = 0;

// LOCALIZATION:
static Coordinate currentCoordinate = START_CELL_COORDINATE;
static DIRECTIONS currentHeading = DIRECTIONS::WEST;
static uint8_t routeIndex = 0;
static bool isExiting = false;

static float averageOdmetryAtLastCapture = 0.0f;
static uint8_t cellsMovedSinceLastCapture = 0; // cells already counted by navigationTrackCellOnStraight()

// TURNING:
static float currentAngleOffsetFromAnchorDirection = 0.0f;
static Odometry lastOdometryForAngleCalculation = {0.0, 0.0};
static TURN_ACTION plannedTurnAction = TURN_ACTION::STRAIGHT;

// TURNING diagnostics:
#define TURNING_DEBUG_PRINT_INTERVAL_MILLI_SECONDS 250 // turn status line, only with DEBUG_MESSAGES
#define TURNING_STALL_WARNING_MILLI_SECONDS 1000       // no wheel movement this long while turning -> warning
static Odometry turningStartOdometry = {0.0, 0.0};
static unsigned long turningLastMovementTimeInMilliSeconds = 0;
static unsigned long turningLastDebugPrintTimeInMilliSeconds = 0;
static bool turningStallReported = false;

// ALIGNING:
static float targetOdometryWhereAligned = 0.0f;

// BLIND TRAVERSAL:
static float blindStartOdometry = 0.0f;
static bool isBlindTurn = false;

// APPROACHING:
static float approachingStartAverageOdometry = 0.0f;
static float approachingLastAverageOdometry = 0.0f;
static unsigned long approachingLastMovementTimeInMilliSeconds = 0;

// UTILS:
static unsigned long stateEntryTimeInMilliSeconds = 0;
static const __FlashStringHelper *stopReason = nullptr;
static LINE_FEATURE lastCapturedLineFeature = LINE_FEATURE::UNKNOWN;

static void navigationSetExitMode(bool enabled)
{
  isExiting = enabled;
}

static void navigationTransitionToState(STATE state)
{
  stateSetState(state);
  stateEntryTimeInMilliSeconds = millis();

  switch (state)
  {
  case STATE::FOLLOWING:
    linesensorArmDetector();
    isBlindTurn = false;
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
    DEBUG_PRINTLN(F("event:turnStart,action:"), turnActionToString(plannedTurnAction), F(",targetDeg:"), (int)turnActionToAngle(plannedTurnAction), F(",heading:"), directionToString(currentHeading), F(",lastFeature:"), lineFeatureToString(lastCapturedLineFeature));
    break;

  case STATE::APPROACHING:
    linesensorDisarmDetector();
    approachingStartAverageOdometry = driveGetAverageOdemetry();
    approachingLastAverageOdometry = approachingStartAverageOdometry;
    approachingLastMovementTimeInMilliSeconds = millis();
    DEBUG_PRINTLN(F("event:objectDetected,mm:"), (int)ultrasonicGetDistanceMilliMeter());
    break;

  case STATE::BLIND_TRAVERSAL:
    linesensorDisarmDetector();
    blindStartOdometry = driveGetAverageOdemetry();
    break;

  case STATE::GRABBING:
    linesensorDisarmDetector();
    ultrasonicSetEnabled(false); // the arm goes down in front of the sensor while grabbing
    servosStartGrabAndLift();
    break;

  case STATE::STOPPED:
    if (stopReason == nullptr)
      stopReason = F("no reason");
    DEBUG_PRINT(F("event:stop,reason:"), stopReason, F(",row:"), currentCoordinate.row, F(",col:"), currentCoordinate.col, F(",heading:"), directionToString(currentHeading), F(",index:"), routeIndex, F(",routeTurn:"));
    if (routeIndex < ROUTE_FOR_STRATEGY_ROUTE_LEN)
    {
      DEBUG_PRINT(turnActionToString(ROUTE_FOR_STRATEGY_ROUTE[routeIndex]));
    }
    else
    {
      DEBUG_PRINT(F("end"));
    }
    DEBUG_PRINTLN(F(",feature:"), lineFeatureToString(lastCapturedLineFeature), F(",action:"), turnActionToString(plannedTurnAction));
    break;

  case STATE::RECOVERING:
  case STATE::UNKNOWN:
  default:
    break;
  }

  if (state == STATE::STOPPED)
    navigationSetExitMode(false);
}

void navigationStart()
{
  currentCoordinate = START_CELL_COORDINATE;
  currentHeading = DIRECTIONS::WEST;
  routeIndex = 0;
  navigationSetExitMode(false);
  averageOdmetryAtLastCapture = driveGetAverageOdemetry();
  cellsMovedSinceLastCapture = 0;

  currentAngleOffsetFromAnchorDirection = 0.0f;
  lastOdometryForAngleCalculation = driveGetOdometry();
  plannedTurnAction = TURN_ACTION::STRAIGHT;

  targetOdometryWhereAligned = driveGetAverageOdemetry();

  blindStartOdometry = 0.0f;
  isBlindTurn = false;

  stopReason = nullptr;
  lastCapturedLineFeature = LINE_FEATURE::UNKNOWN;
  cylindersPickedUp = 0;
  ultrasonicSetEnabled(true); // in case the last run was stopped in the middle of a grab

  linesensorStart();

  navigationTransitionToState(STATE::FOLLOWING);
}

bool navigationStartExiting()
{
  if (currentCoordinate.row >= MAZE_ROWS || currentCoordinate.col >= MAZE_COLS)
    return false;
  switch (currentHeading)
  {
  case DIRECTIONS::NORTH:
  case DIRECTIONS::EAST:
  case DIRECTIONS::SOUTH:
  case DIRECTIONS::WEST:
    break;
  default:
    return false;
  }
  DIRECTIONS exitDirection = cellAt(currentCoordinate).nextDirToExit();
  if (neighborIndex(currentCoordinate, exitDirection) == CELL_WALL)
    return false;

  averageOdmetryAtLastCapture = driveGetAverageOdemetry();
  cellsMovedSinceLastCapture = 0;
  stopReason = nullptr;
  navigationSetExitMode(true);
  ultrasonicSetEnabled(false);
  navigationTransitionToState(STATE::FOLLOWING);
  DEBUG_PRINTLN(F("event:exiting,cylinders:"), cylindersPickedUp,
                F(",row:"), currentCoordinate.row,
                F(",col:"), currentCoordinate.col,
                F(",heading:"), directionToString(currentHeading));
  return true;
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

// True if the map has a wall on the side of the current cell the robot is facing and the
// robot is far enough into the cell that the ultrasonic sensor can see that wall.
// Before that point (just after entering the cell), an object ahead is a cylinder.
static bool navigationIsFacingWallInCurrentCell()
{
  if (currentCoordinate.row >= MAZE_ROWS || currentCoordinate.col >= MAZE_COLS)
    return false;
  if (!cellAt(currentCoordinate).hasWall(currentHeading))
    return false;

  // Distance past the center of the current cell: the capture reference is a cell center,
  // and each counted cell adds one cell length. Runs from -150 (entering) to +150.
  float distanceSinceLastCapture = driveGetAverageOdemetry() - averageOdmetryAtLastCapture;
  float positionPastCellCenter = distanceSinceLastCapture - cellsMovedSinceLastCapture * DISTANCE_BETWEEN_CELL_CENTERS;
  return positionPastCellCenter > WALL_CHECK_FROM_PAST_CELL_CENTER_MM;
}

static void doFollowingRoutine()
{
  if (!isExiting && !navigationIsFacingWallInCurrentCell() && navigationObjectIsWithin(APPROACHING_START_DISTANCE_MM))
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

static void navigationAnchorCellTrackingAtBlindCenter()
{
  averageOdmetryAtLastCapture = driveGetAverageOdemetry() + DISTANCE_TO_BLIND_CELL_CENTER_MM;
  cellsMovedSinceLastCapture = 0;
}

static void navigationPrintCell(const __FlashStringHelper *event)
{
  DEBUG_PRINTLN(F("event:cell,row:"), currentCoordinate.row, F(",col:"), currentCoordinate.col,
                F(",heading:"), directionToString(currentHeading),
                F(",distMm:"), (int)(driveGetAverageOdemetry() - averageOdmetryAtLastCapture),
                F(",at:"), event);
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
      DEBUG_PRINTLN(F("event:cellEdge,row:"), currentCoordinate.row, F(",col:"), currentCoordinate.col);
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

static bool exitPathMatchesFeature(LINE_FEATURE feature)
{
  DIRECTIONS desiredDirection = cellAt(currentCoordinate).nextDirToExit();
  TURN_ACTION desiredTurn = relativeTurn(currentHeading, desiredDirection);
  return neighborIndex(currentCoordinate, desiredDirection) != CELL_WALL &&
         lineFeatureAllowsTurnAction(feature, desiredTurn);
}

static void planActionsFromFeatureForExit(LINE_FEATURE feature)
{
  if (!exitPathMatchesFeature(feature))
  {
    stopReason = F("shortest exit path is not available at feature");
    plannedTurnAction = TURN_ACTION::UNKNOWN;
    return;
  }
  plannedTurnAction = relativeTurn(currentHeading, cellAt(currentCoordinate).nextDirToExit());
}

void planActionsFromFeature(LINE_FEATURE feature)
{
  if (isExiting)
  {
    planActionsFromFeatureForExit(feature);
  }
  else if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::MAP)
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

static bool tryHandleBlindCellEntry()
{
  if (isExiting)
  {
    if (cellAt(currentCoordinate).lines() != 0)
    {
      DIRECTIONS previousDirection = leftOf(leftOf(currentHeading));
      Coordinate previousCoordinate = neighborCoordinate(currentCoordinate, previousDirection);
      if (previousCoordinate.row < MAZE_ROWS &&
          previousCoordinate.col < MAZE_COLS &&
          neighborIndex(previousCoordinate, currentHeading) >= 0 &&
          cellAt(previousCoordinate).lines() == 0)
      {
        Coordinate trackedCoordinate = currentCoordinate;
        currentCoordinate = previousCoordinate;
        DEBUG_PRINTLN(F("event:coordinateCorrected,reason:blindCell,fromRow:"), trackedCoordinate.row,
                      F(",fromCol:"), trackedCoordinate.col,
                      F(",row:"), currentCoordinate.row,
                      F(",col:"), currentCoordinate.col);
      }

      if (cellAt(currentCoordinate).lines() != 0)
      {
        if (neighborIndex(currentCoordinate, currentHeading) < 0)
        {
          return false;
        }

        Coordinate nextCoordinate = neighborCoordinate(currentCoordinate, currentHeading);
        if (cellAt(nextCoordinate).lines() != 0)
        {
          return false;
        }
        currentCoordinate = nextCoordinate;
      }
    }

    DIRECTIONS desiredDirection = cellAt(currentCoordinate).nextDirToExit();
    if (neighborIndex(currentCoordinate, desiredDirection) == CELL_WALL)
    {
      stopReason = F("exit path is blocked from blind cell");
      navigationTransitionToState(STATE::STOPPED);
      return true;
    }

    plannedTurnAction = relativeTurn(currentHeading, desiredDirection);
    navigationAnchorCellTrackingAtBlindCenter();
    navigationTransitionToState(STATE::BLIND_TRAVERSAL);
    return true;
  }

  if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::MAP)
  {
    if (cellAt(currentCoordinate).lines() != 0)
    {
      if (neighborIndex(currentCoordinate, currentHeading) < 0)
      {
        return false;
      }

      Coordinate nextCoordinate = neighborCoordinate(currentCoordinate, currentHeading);
      if (cellAt(nextCoordinate).lines() != 0)
      {
        return false;
      }
      currentCoordinate = nextCoordinate;
    }

    if (routeIndex >= ROUTE_FOR_STRATEGY_ROUTE_LEN)
    {
      stopReason = F("end of route at blind cell");
      plannedTurnAction = TURN_ACTION::UNKNOWN;
      navigationTransitionToState(STATE::STOPPED);
      return true;
    }

    plannedTurnAction = ROUTE_FOR_STRATEGY_ROUTE[routeIndex];
    DIRECTIONS desiredDirection = newHeadingAfterAppliedTurnAction(currentHeading, plannedTurnAction);
    if (neighborIndex(currentCoordinate, desiredDirection) < 0)
    {
      stopReason = F("blind-cell route turn is blocked");
      plannedTurnAction = TURN_ACTION::UNKNOWN;
      navigationTransitionToState(STATE::STOPPED);
      return true;
    }

    routeIndex++;
    navigationAnchorCellTrackingAtBlindCenter();
    navigationTransitionToState(STATE::BLIND_TRAVERSAL);
    return true;
  }

  if (NAVIGATION_STRATEGY_CHOICE == NAVIGATION_STRATEGY::ROUTE)
  {
    if (routeIndex >= ROUTE_FOR_STRATEGY_ROUTE_LEN || ROUTE_FOR_STRATEGY_ROUTE[routeIndex] == TURN_ACTION::AROUND)
    {
      return false;
    }
    plannedTurnAction = ROUTE_FOR_STRATEGY_ROUTE[routeIndex++];
    navigationAnchorCellTrackingAtBlindCenter();
    navigationTransitionToState(STATE::BLIND_TRAVERSAL);
    return true;
  }

  return false;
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
    else if (capturedLineFeature == LINE_FEATURE::LINE_END && tryHandleBlindCellEntry())
    {
      return;
    }

    if (isExiting && capturedLineFeature == LINE_FEATURE::LINE_END &&
        currentCoordinate.row == EXIT_CELL_COORDINATE.row &&
        currentCoordinate.col == EXIT_CELL_COORDINATE.col &&
        currentHeading == EXIT_DIRECTION)
    {
      stopReason = F("exit reached");
      navigationTransitionToState(STATE::STOPPED);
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

  if (isBlindTurn)
  {
    if (turnedAngleInTurnDirection >= targetAngleMagnitude)
    {
      currentHeading = newHeadingAfterAppliedTurnAction(currentHeading, plannedTurnAction);
      averageOdmetryAtLastCapture = driveGetAverageOdemetry();
      cellsMovedSinceLastCapture = 0;
      isBlindTurn = false;
      plannedTurnAction = TURN_ACTION::STRAIGHT;
      navigationTransitionToState(STATE::BLIND_TRAVERSAL);
      return;
    }
    driveSetTargetMotorSpeed(-targetAngleSign * TURNING_SPEED_MM_PER_SECOND, targetAngleSign * TURNING_SPEED_MM_PER_SECOND);
    return;
  }

  bool hasPassedMinimumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude - TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES;
  bool hasPassedMaximumAngle = turnedAngleInTurnDirection >= targetAngleMagnitude + TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES;
  bool isLineCentered = linesensorCenterIsDark() && fabs(linesensorGetError()) < TURNING_LINE_CENTERED_MAX_ERROR;

  unsigned long now = millis();
  if (DEBUG_MESSAGES && now - turningLastDebugPrintTimeInMilliSeconds >= TURNING_DEBUG_PRINT_INTERVAL_MILLI_SECONDS)
  {
    turningLastDebugPrintTimeInMilliSeconds = now;
    DEBUG_PRINTLN(F("event:turning,ms:"), now - stateEntryTimeInMilliSeconds,
                  F(",angle:"), (int)currentAngleOffsetFromAnchorDirection,
                  F(",minDeg:"), (int)(targetAngleMagnitude - TURNING_ANGLE_MINIMUM_MARGIN_PRE_TARGET_DEGREES),
                  F(",maxDeg:"), (int)(targetAngleMagnitude + TURNING_ANGLE_MAXIMUM_MARGIN_POST_TARGET_DEGREES),
                  F(",minOk:"), hasPassedMinimumAngle,
                  F(",centerDark:"), linesensorCenterIsDark(),
                  F(",errPct:"), (int)(linesensorGetError() * 100),
                  F(",centered:"), isLineCentered,
                  F(",dL:"), (int)(currentOdometry.leftMotorDistanceMilliMeter - turningStartOdometry.leftMotorDistanceMilliMeter),
                  F(",dR:"), (int)(currentOdometry.rightMotorDistanceMilliMeter - turningStartOdometry.rightMotorDistanceMilliMeter),
                  F(",stillMs:"), now - turningLastMovementTimeInMilliSeconds);
  }

  if (!turningStallReported && now - turningLastMovementTimeInMilliSeconds >= TURNING_STALL_WARNING_MILLI_SECONDS)
  {
    turningStallReported = true;
    DEBUG_PRINTLN(F("event:turnStall,ms:"), TURNING_STALL_WARNING_MILLI_SECONDS);
  }

  if (hasPassedMaximumAngle)
  {
    stopReason = F("turn passed max angle without finding line");
    navigationTransitionToState(STATE::STOPPED);
    return;
  }

  if (hasPassedMinimumAngle && isLineCentered)
  {
    currentHeading = newHeadingAfterAppliedTurnAction(currentHeading, plannedTurnAction);
    averageOdmetryAtLastCapture = driveGetAverageOdemetry() - ALIGNING_DISTANCE_MM;
    cellsMovedSinceLastCapture = 0;
    navigationTransitionToState(STATE::FOLLOWING);
    return;
  }

  driveSetTargetMotorSpeed(-targetAngleSign * TURNING_SPEED_MM_PER_SECOND, targetAngleSign * TURNING_SPEED_MM_PER_SECOND);
}

static void doBlindTraversalRoutine()
{
  float traveled = driveGetAverageOdemetry() - blindStartOdometry;

  // Safety cutoff in case the robot misses the exit line
  if (traveled > DISTANCE_BETWEEN_CELL_CENTERS * 1.5f)
  {
    stopReason = F("blind traversal exceeded max distance without finding line");
    navigationTransitionToState(STATE::STOPPED);
    return;
  }

  // Case 1: Need to turn inside the blind cell -> drive to cell center (~182 mm past LINE_END capture), then turn
  if (plannedTurnAction != TURN_ACTION::STRAIGHT)
  {
    if (traveled >= DISTANCE_TO_BLIND_CELL_CENTER_MM)
    {
      isBlindTurn = true;
      navigationTransitionToState(STATE::TURNING);
      return;
    }
  }
  else if (linesensorAnyIsDark())
  {
    // Case 2: Driving straight through or exiting after a blind turn -> resume line following on contact
    navigationTransitionToState(STATE::FOLLOWING);
    return;
  }

  driveSetTargetMotorSpeed(BLIND_SPEED_MM_PER_SECOND, BLIND_SPEED_MM_PER_SECOND);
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

  DEBUG_PRINTLN(F("event:approachDone,mm:"), (int)ultrasonicGetDistanceMilliMeter(), F(",rolledMm:"), (int)(averageOdometry - approachingStartAverageOdometry), F(",stopped:"), hasStopped);
  navigationTransitionToState(STATE::GRABBING);
}

static void doGrabbingRoutine()
{
  // the drive routine keeps the robot stopped in this state
  doServosGrabAndLiftRoutine();
  if (!servosIsGrabAndLiftDone())
    return;

  // only counted once the whole grab and lift sequence has finished
  if (isExiting)
  {
    navigationTransitionToState(STATE::FOLLOWING);
    return;
  }

  cylindersPickedUp++;
  ultrasonicSetEnabled(true); // arm is back up on top, look for objects again from scratch
  DEBUG_PRINTLN(F("event:cylinder,count:"), cylindersPickedUp, F(",of:"), CYLINDERS_TO_COLLECT);

  if (cylindersPickedUp >= CYLINDERS_TO_COLLECT)
  {
    if (!navigationStartExiting())
    {
      stopReason = F("cannot start exit from current pose");
      navigationTransitionToState(STATE::STOPPED);
    }
  }
  else
  {
    navigationTransitionToState(STATE::FOLLOWING); // keep exploring
  }
}

static void doDefaultRoutine()
{
  // maybe just stop?
}

void doNavigationRoutine(STATE state)
{
  if (state != STATE::TURNING || !isBlindTurn)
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

  case STATE::BLIND_TRAVERSAL:
    doBlindTraversalRoutine();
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