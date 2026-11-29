
#include "linesensor.h"
#include "linesensorevidencerow.h"
#include "../utils/ringbuffer.h"
#include "../drive/drive.h"
#include <QTRSensors.h>

#define BUFFER_SIZE 64
#define SENSOR_COUNT 6
#define CENTER_POSITION ((SENSOR_COUNT - 1) * 1000.0f / 2.0f)

#define DISTANCE_BETWEEN_SCANS_MM 3

#define MINIMUM_CONSECUTIVE_MM 9
#define MINIMUM_CONSECUTIVE_ROWS ((MINIMUM_CONSECUTIVE_MM + DISTANCE_BETWEEN_SCANS_MM - 1)  / DISTANCE_BETWEEN_SCANS_MM)
static_assert(MINIMUM_CONSECUTIVE_ROWS >= 2);

#define MINIMUM_BRANCH_MM 12
#define MINIMUM_BRANCH_ROWS ((MINIMUM_BRANCH_MM + DISTANCE_BETWEEN_SCANS_MM - 1) / DISTANCE_BETWEEN_SCANS_MM)
static_assert(MINIMUM_BRANCH_ROWS > MINIMUM_CONSECUTIVE_ROWS);

#define KP 1.0f
#define KD 0.00f
#define D_FILTER 0.3f

static QTRSensors qtr;
static uint16_t sensorValues[SENSOR_COUNT];
static uint16_t position = 0;

static float lastError = 0; //helper to caluclate derivative
static float derivativeError = 0;

static RingBuffer<LineSensorBufferRow,BUFFER_SIZE> buffer;

static float lastAverageOdometryWhenPushedToBuffer = 0;
static uint8_t consecutiveMatchingRows = 0;
static uint8_t rowsSinceFeatureStart = 0;


static LINE_FEATURE capturedLineFeature = LINE_FEATURE::UNKNOWN;
static LINE_SENSOR_FEATURE_DETECTION_STATE linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::OFF;

void linesensorInit() {
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A5, A4, A3, A2, A1, A0}, SENSOR_COUNT);
}

static void linesensorResetDetection(){
  buffer.clear();
  rowsSinceFeatureStart = 0;
  consecutiveMatchingRows = 0;
  capturedLineFeature = LINE_FEATURE::UNKNOWN;
}

void linesensorStart(){
  
  linesensorResetDetection();

  lastAverageOdometryWhenPushedToBuffer = driveGetAverageOdemetry();
  lastError = linesensorGetError();
  derivativeError = 0;
}

void linesensorCalibrate() {
  qtr.calibrate();
}

static void linesensorUpdatePosition(){
  position = qtr.readLineBlack(sensorValues);
}

static void linesensorUpdateDerivateError(float deltaAverageOdometry){
  float currentError = linesensorGetError();
  float rawDerivativeError = (currentError - lastError) / deltaAverageOdometry;
  lastError = currentError;
  derivativeError += D_FILTER * (rawDerivativeError - derivativeError);
}

LINE_SENSOR_FEATURE_DETECTION_STATE linesensorGetFeatureDetectionState(){
  return linesensorFeatureDetectionState;
}

void linesensorSetFeatureDetectionStateToWatching(){
  linesensorResetDetection();
  linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::WATCHING;
}

void linesensorSetFeatureDetectionStateToOff(){
  linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::OFF;
}

LINE_FEATURE linesensorConsumeLineFeature(){
  if (linesensorFeatureDetectionState != LINE_SENSOR_FEATURE_DETECTION_STATE::CAPTURED) return LINE_FEATURE::UNKNOWN;
  linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::OFF;
  LINE_FEATURE result = capturedLineFeature;
  capturedLineFeature = LINE_FEATURE::UNKNOWN;
  return result;
}

uint16_t linesensorGetPosition() {
  return position;  
}

float linesensorGetError() {
  return ((float)position - CENTER_POSITION) / CENTER_POSITION;
}

float linesensorGetControlSignal(){
  return KP * linesensorGetError() + KD * derivativeError;
}

bool linesensorIsLineVisable(){
  if (buffer.size() < MINIMUM_CONSECUTIVE_ROWS) return true;
  bool linesensorIsLineVisable = false;
  for(uint8_t i = 0; i < MINIMUM_CONSECUTIVE_ROWS; i++){ 
    linesensorIsLineVisable = linesensorIsLineVisable || buffer.getElementAtIndexBeforeNewest(i).anyIsDark();
  }
  return linesensorIsLineVisable;
}

static bool lineSensorBufferRowIsFeatureStart(LineSensorBufferRow row){
  return 
    (row.centerIsDark() && (row.leftIsDark() || row.rightIsDark())) || //turn or junction or crossing starts
    row.allIsLight(); //line missing  
}

static bool lineSensorBufferRowIsFeatureEnd(LineSensorBufferRow row){
  return
    (row.centerIsDark() && !row.leftIsDark() && !row.rightIsDark()) || //line found - turn or junction or crossing end
    row.allIsLight(); //line missing
}

static LINE_FEATURE linesensorClassify(){
  //Check if continous forward:
  uint8_t numberOfRowsWhereCenterDark = 0;
  for(uint8_t i = 0; i < MINIMUM_CONSECUTIVE_ROWS; i++){ 
    if (buffer.getElementAtIndexBeforeNewest(i).centerIsDark()) numberOfRowsWhereCenterDark++;
  }

  //Check if continous left and/or right:
  uint8_t numberOfRowsWhereLeftDark = 0;
  uint8_t numberOfRowsWhereRightDark = 0;
  for(uint8_t i = MINIMUM_CONSECUTIVE_ROWS; i < rowsSinceFeatureStart; i++){ //see if the line continoues to the left and or right
    LineSensorBufferRow row = buffer.getElementAtIndexBeforeNewest(i);
    if (row.leftIsDark()) numberOfRowsWhereLeftDark++;
    if (row.rightIsDark()) numberOfRowsWhereRightDark++;
  }

  bool lineContinousForward = numberOfRowsWhereCenterDark == MINIMUM_CONSECUTIVE_ROWS;
  bool lineContinousLeft    = numberOfRowsWhereLeftDark >= MINIMUM_BRANCH_ROWS;
  bool lineContinousRight   = numberOfRowsWhereRightDark >= MINIMUM_BRANCH_ROWS;

  //Classify:
  if (lineContinousForward){ // ┿ ┫ ┣ ┃
    if (lineContinousLeft && lineContinousRight) {
      return LINE_FEATURE::CROSSING; //┿
    } else if (lineContinousLeft) {
      return LINE_FEATURE::LEFT_T; //┫
    } else if (lineContinousRight) {
      return LINE_FEATURE::RIGHT_T; //┣
    } else {
      return LINE_FEATURE::LINE; //┃ should never return this
    }
  } else {// ┳ ┓ ┏ ╻
    if (lineContinousLeft && lineContinousRight) {
      return LINE_FEATURE::STRAIGHT_T; //┳
    } else if (lineContinousLeft) {
      return LINE_FEATURE::LEFT_TURN; // ┓
    } else if (lineContinousRight) {
      return LINE_FEATURE::RIGHT_TURN; //┏
    } else {
      return LINE_FEATURE::LINE_END; //╻
    }
  }
}

static void doWatchingRoutine(){
  LineSensorBufferRow row = buffer.getNewest();
  if (!lineSensorBufferRowIsFeatureStart(row)) {
    consecutiveMatchingRows = 0;
    return;
  } 
  consecutiveMatchingRows++;
  if (!(consecutiveMatchingRows >= MINIMUM_CONSECUTIVE_ROWS)){
    return;
  }
  consecutiveMatchingRows = 0;
  rowsSinceFeatureStart = MINIMUM_CONSECUTIVE_ROWS;
  linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::RECORDING;
}

static void doRecordingRoutine(){
  rowsSinceFeatureStart++;
  if (rowsSinceFeatureStart > (BUFFER_SIZE - 1)){
    capturedLineFeature = LINE_FEATURE::UNKNOWN;
    linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::CAPTURED;
    return;
  }
  
  LineSensorBufferRow row = buffer.getNewest();
  if (!lineSensorBufferRowIsFeatureEnd(row)) {
    consecutiveMatchingRows = 0;
    return;
  } 
  consecutiveMatchingRows++;

  if (!(consecutiveMatchingRows >= MINIMUM_CONSECUTIVE_ROWS)){
    return;
  }
  capturedLineFeature = linesensorClassify();
  linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::CAPTURED;
}

static void doLineSensorSubRoutine(){
  switch (linesensorFeatureDetectionState)
  {
  case LINE_SENSOR_FEATURE_DETECTION_STATE::WATCHING:
    doWatchingRoutine();
    break;
  
  case LINE_SENSOR_FEATURE_DETECTION_STATE::RECORDING:  
    doRecordingRoutine();
    break;

  default:
    //nothing
    break;
  }
}

void doLineSensorRoutine() {  
  linesensorUpdatePosition();

  float currentAverageOdometry = driveGetAverageOdemetry();
  float deltaOdometry = currentAverageOdometry - lastAverageOdometryWhenPushedToBuffer;

  if (deltaOdometry >= DISTANCE_BETWEEN_SCANS_MM){
    linesensorUpdateDerivateError(deltaOdometry);
    lastAverageOdometryWhenPushedToBuffer = currentAverageOdometry;

    LineSensorBufferRow row = LineSensorBufferRow::fromSensorValues(sensorValues, buffer.getNewest());
    buffer.push(row);

    doLineSensorSubRoutine();
  }
}