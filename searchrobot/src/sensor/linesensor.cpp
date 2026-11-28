
#include "linesensor.h"
#include "linesensorevidencerow.h"
#include "../utils/ringbuffer.h"
#include "../drive/drive.h"
#include <QTRSensors.h>

#define BUFFER_SIZE 64
#define DISTANCE_BETWEEN_SCANS_MM 3
#define SENSOR_COUNT 6
#define CENTER_POSITION ((SENSOR_COUNT - 1) * 1000.0f / 2.0f)
#define MINIMUM_CONSECUTIVE_ABNORMAL_ROWS 3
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
static uint8_t consecuiveAbnormalRows = 0;
static uint8_t abnormalityStartIndex = 0;

static STATE lastState = STATE::UNKNOWN;

static LINE_FEATURE capturedLineFeature = LINE_FEATURE::UNKNOWN;
static LINE_SENSOR_FEATURE_DETECTION_STATE linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::OFF;

void linesensorInit() {
  qtr.setTypeAnalog();
  qtr.setSensorPins((const uint8_t[]){A5, A4, A3, A2, A1, A0}, SENSOR_COUNT);
}

void linesensorReset(){
  buffer.clear();
  abnormalityStartIndex = 0;
  consecuiveAbnormalRows = 0;
  lastAverageOdometryWhenPushedToBuffer = 0;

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
  if (linesensorFeatureDetectionState == LINE_SENSOR_FEATURE_DETECTION_STATE::OFF){
    linesensorReset();
    linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::WATCHING;
  }
}

void linesensorSetFeatureDetectionStateToOff(){
  if (linesensorFeatureDetectionState == LINE_SENSOR_FEATURE_DETECTION_STATE::WATCHING){
    linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::OFF;
  }
}

LINE_FEATURE linesensorConsumeLineFeature(){
  if (linesensorFeatureDetectionState != LINE_SENSOR_FEATURE_DETECTION_STATE::CAPTURED) return LINE_FEATURE::UNKNOWN;
  linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::WATCHING;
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

bool linesensorIsDetectingLine(){
  bool linesensorIsDetectingLine = true;
  for(uint8_t i = 0; i < MINIMUM_CONSECUTIVE_ABNORMAL_ROWS; i++){ 
    linesensorIsDetectingLine = linesensorIsDetectingLine && buffer.getElementAtIndexBeforeNewest(i).anyIsDark();
  }
  return linesensorIsDetectingLine;
}

bool lineSensorBufferRowIsAbnormalForStateFollowing(LineSensorBufferRow row){
  return 
    (row.centerIsDark() && (row.leftIsDark() || row.rightIsDark())) || //turn or junction or crossing starts
    row.allIsLight(); //line missing  
}

bool lineSensorBufferRowIsAbnormalForStateExaming(LineSensorBufferRow row){
  return
    (row.centerIsDark() && !row.leftIsDark() && !row.rightIsDark()) || //line found - turn or junction or crossing end
    row.allIsLight(); //line missing
}

LINE_FEATURE linesensorClassify(RingBuffer<LineSensorBufferRow,BUFFER_SIZE> buffer){
  //Check if continous forward:
  bool lineContinousForward = true;
  for(uint8_t i = 0; i < MINIMUM_CONSECUTIVE_ABNORMAL_ROWS; i++){ 
    lineContinousForward = lineContinousForward && buffer.getElementAtIndexBeforeNewest(i).centerIsDark();
  }

  //Check if continous left and/or right:
  bool lineContinousLeft = true;
  bool lineContinousRight = true;
  for(uint8_t i = MINIMUM_CONSECUTIVE_ABNORMAL_ROWS; i < abnormalityStartIndex; i++){ //see if the line continoues to the left and or right
    lineContinousLeft = lineContinousLeft && buffer.getElementAtIndexBeforeNewest(i).leftIsDark();
    lineContinousRight = lineContinousRight && buffer.getElementAtIndexBeforeNewest(i).rightIsDark();
  }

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

static void doFollowingRoutine(){
  LineSensorBufferRow row = buffer.getNewest();
  if (!lineSensorBufferRowIsAbnormalForStateFollowing(row)) {
    consecuiveAbnormalRows = 0;
    return;
  } 
  consecuiveAbnormalRows++;
  if (!(consecuiveAbnormalRows >= MINIMUM_CONSECUTIVE_ABNORMAL_ROWS)){
    return;
  }
  abnormalityStartIndex + MINIMUM_CONSECUTIVE_ABNORMAL_ROWS;
  linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::RECORDING;
}

static void doExamingRoutine(){
  LineSensorBufferRow row = buffer.getNewest();
  abnormalityStartIndex++;
  if (abnormalityStartIndex > (BUFFER_SIZE - 1)){
    linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::OFF;
    return;
  }

  if (!lineSensorBufferRowIsAbnormalForStateExaming(row)) {
    consecuiveAbnormalRows = 0;
    return;
  } 
  consecuiveAbnormalRows++;

  if (!(consecuiveAbnormalRows >= MINIMUM_CONSECUTIVE_ABNORMAL_ROWS)){
    return;
  }
  capturedLineFeature = linesensorClassify(buffer);
  linesensorFeatureDetectionState = LINE_SENSOR_FEATURE_DETECTION_STATE::CAPTURED;

  linesensorReset();
}

static void doLineSensorSubRoutine(STATE state){
  switch (state)
  {
  case STATE::FOLLOWING:
    doFollowingRoutine();
    break;
  
  case STATE::EXAMING:  
    doExamingRoutine();
    break;

  default:
    linesensorReset();
    break;
  }
}

void doLineSensorRoutine(STATE state) {
  if (state != lastState) {
    lastState = state;
    linesensorReset();
  }
  
  linesensorUpdatePosition();

  float currentAverageOdometry = driveGetAverageOdemetry();
  float deltaOdometry = currentAverageOdometry - lastAverageOdometryWhenPushedToBuffer;

  if (deltaOdometry >= DISTANCE_BETWEEN_SCANS_MM){
    linesensorUpdateDerivateError(deltaOdometry);
    lastAverageOdometryWhenPushedToBuffer = currentAverageOdometry;

    LineSensorBufferRow row = LineSensorBufferRow::fromSensorValues(sensorValues, buffer.getNewest());
    buffer.push(row);

    doLineSensorSubRoutine(state);
  }
}