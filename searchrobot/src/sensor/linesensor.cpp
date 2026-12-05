
#include "linesensor.h"
#include "linesensorevidencerow.h"
#include "../utils/ringbuffer.h"
#include "../drive/drive.h"
#include <QTRSensors.h>
#include "../utils/debug.h"

#define BUFFER_SIZE 64
#define SENSOR_COUNT 6
#define CENTER_POSITION ((SENSOR_COUNT - 1) * 1000.0f / 2.0f)

#define MINIMUM_BRANCH_MM 6
#define MINIMUM_BRANCH_ROWS ((MINIMUM_BRANCH_MM + LINESENSOR_DISTANCE_BETWEEN_SCANS_MM - 1) / LINESENSOR_DISTANCE_BETWEEN_SCANS_MM)
static_assert(MINIMUM_BRANCH_ROWS > 0);

#define KP 3.0f
#define KD 0.00f
#define D_FILTER 0.3f

// Which terrain's saved calibration to load at startup: 1 = maze, 2 = lab black tape.
#define TERRAIN 2

// Saved calibration per terrain. To update: enter CALIBRATING mode, sweep the
// sensor over the line and the surface, leave CALIBRATING mode, then paste the
// two printed lines over the pair for that terrain below.
#if TERRAIN == 1
// Terrain 1: maze
static const uint16_t CALIBRATION_MIN[SENSOR_COUNT] = {391, 393, 314, 403, 347, 468};
static const uint16_t CALIBRATION_MAX[SENSOR_COUNT] = {964, 876, 905, 952, 932, 969};
#define TERRAIN_NAME "1 (maze)"
#elif TERRAIN == 2
// Terrain 2: lab black tape
static const uint16_t CALIBRATION_MIN[SENSOR_COUNT] = {451, 401, 334, 397, 338, 475};
static const uint16_t CALIBRATION_MAX[SENSOR_COUNT] = {1023, 1023, 1023, 1023, 1023, 1023};
#define TERRAIN_NAME "2 (lab)"
#else
#error "TERRAIN must be 1 or 2"
#endif

static QTRSensors qtr;
static uint16_t sensorValues[SENSOR_COUNT];
static uint16_t position = 0;

static float lastError = 0; //helper to caluclate derivative
static float derivativeError = 0;

static RingBuffer<LineSensorBufferRow,BUFFER_SIZE> buffer;

static float lastRowAverageOdometry = 0;
static float nextRowAverageOdometry = 0;
static uint8_t consecutiveMatchingRows = 0;
static uint8_t rowsSinceFeatureStart = 0;

static LINE_FEATURE capturedLineFeature = LINE_FEATURE::UNKNOWN;
static DETECTOR_PHASE detectorPhase = DETECTOR_PHASE::OFF;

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

  lastRowAverageOdometry = driveGetAverageOdemetry();
  nextRowAverageOdometry = lastRowAverageOdometry + LINESENSOR_DISTANCE_BETWEEN_SCANS_MM;
  lastError = linesensorGetError();
  derivativeError = 0;
}

// The library only allocates its min/max arrays inside calibrate().
// Writing to them before that goes through null pointers.
static bool linesensorEnsureCalibrationAllocated(){
  if (!qtr.calibrationOn.initialized) qtr.calibrate();
  return qtr.calibrationOn.initialized;
}

void linesensorLoadCalibration(){
  if (!linesensorEnsureCalibrationAllocated()){
    Serial.println("ERROR: could not allocate calibration arrays");
    return;
  }
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    qtr.calibrationOn.minimum[i] = CALIBRATION_MIN[i];
    qtr.calibrationOn.maximum[i] = CALIBRATION_MAX[i];
  }
  Serial.print("Loaded saved calibration for terrain ");
  Serial.println(TERRAIN_NAME);
}

void linesensorStartCalibration(){
  // Clear the loaded values so the sweep starts from scratch.
  if (linesensorEnsureCalibrationAllocated()) qtr.resetCalibration();
}

void linesensorCalibrate() {
  qtr.calibrate();
}

static void linesensorPrintArray(const char* name, const uint16_t* values){
  Serial.print("static const uint16_t ");
  Serial.print(name);
  Serial.print("[SENSOR_COUNT] = {");
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    Serial.print(values[i]);
    if (i < SENSOR_COUNT - 1) Serial.print(", ");
  }
  Serial.println("};");
}

void linesensorPrintCalibration(){
  if (!qtr.calibrationOn.initialized){
    Serial.println("No calibration data");
    return;
  }
  // Same format as the arrays at the top of this file, ready to paste.
  linesensorPrintArray("CALIBRATION_MIN", qtr.calibrationOn.minimum);
  linesensorPrintArray("CALIBRATION_MAX", qtr.calibrationOn.maximum);
}

static void printRingBufferRows(){
  Serial.print(F("CAPTURED:"));
  Serial.print(lineFeatureToString(capturedLineFeature));
  Serial.print(F(" BUFFER rows:"));
  Serial.print(buffer.size());
  Serial.print(F(" rowsSinceFeatureStart:"));
  Serial.println(rowsSinceFeatureStart);
  for (uint8_t i = 0; i < buffer.size(); i++){
    Serial.print(i);
    Serial.print(' ');
    buffer.getElementAtIndexBeforeNewest(i).print(Serial);
    Serial.println();
  }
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

DETECTOR_PHASE linesensorGetDetectorPhase(){
  return detectorPhase;
}

void linesensorArmDetector(){
  linesensorResetDetection();
  detectorPhase = DETECTOR_PHASE::WATCHING;
}

void linesensorDisarmDetector(){
  detectorPhase = DETECTOR_PHASE::OFF;
}

LINE_FEATURE linesensorConsumeLineFeature(){
  if (detectorPhase != DETECTOR_PHASE::CAPTURED) return LINE_FEATURE::UNKNOWN;
  detectorPhase = DETECTOR_PHASE::OFF;
  LINE_FEATURE result = capturedLineFeature;
  capturedLineFeature = LINE_FEATURE::UNKNOWN;
  return result;
}

const __FlashStringHelper* lineFeatureToString(LINE_FEATURE feature){
  switch (feature)
  {
  case LINE_FEATURE::LINE:       return F("LINE");
  case LINE_FEATURE::LEFT_TURN:  return F("LEFT_TURN");
  case LINE_FEATURE::RIGHT_TURN: return F("RIGHT_TURN");
  case LINE_FEATURE::LEFT_T:     return F("LEFT_T");
  case LINE_FEATURE::RIGHT_T:    return F("RIGHT_T");
  case LINE_FEATURE::STRAIGHT_T: return F("STRAIGHT_T");
  case LINE_FEATURE::CROSSING:   return F("CROSSING");
  case LINE_FEATURE::LINE_END:   return F("LINE_END");
  case LINE_FEATURE::MISSING:    return F("MISSING");
  case LINE_FEATURE::UNKNOWN:    return F("UNKNOWN");
  default:                       return F("?");
  }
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
  if (buffer.size() < LINESENSOR_MINIMUM_CONSECUTIVE_ROWS) return true;
  bool linesensorIsLineVisable = false;
  for(uint8_t i = 0; i < LINESENSOR_MINIMUM_CONSECUTIVE_ROWS; i++){ 
    linesensorIsLineVisable = linesensorIsLineVisable || buffer.getElementAtIndexBeforeNewest(i).anyIsDark();
  }
  return linesensorIsLineVisable;
}

bool linesensorCenterIsDark(){
  return sensorValues[2] > DARK_ABOVE || sensorValues[3] > DARK_ABOVE;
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
  for(uint8_t i = 0; i < LINESENSOR_MINIMUM_CONSECUTIVE_ROWS; i++){ 
    if (buffer.getElementAtIndexBeforeNewest(i).centerIsDark()) numberOfRowsWhereCenterDark++;
  }

  //Check if continous left and/or right:
  uint8_t numberOfRowsWhereLeftDark = 0;
  uint8_t numberOfRowsWhereRightDark = 0;
  for(uint8_t i = LINESENSOR_MINIMUM_CONSECUTIVE_ROWS; i < rowsSinceFeatureStart; i++){ //see if the line continoues to the left and or right
    LineSensorBufferRow row = buffer.getElementAtIndexBeforeNewest(i);
    if (row.leftIsDark()) numberOfRowsWhereLeftDark++;
    if (row.rightIsDark()) numberOfRowsWhereRightDark++;
  }

  bool lineContinousForward = numberOfRowsWhereCenterDark == LINESENSOR_MINIMUM_CONSECUTIVE_ROWS;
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
  if (!(consecutiveMatchingRows >= LINESENSOR_MINIMUM_CONSECUTIVE_ROWS)){
    return;
  }
  consecutiveMatchingRows = 0;
  rowsSinceFeatureStart = LINESENSOR_MINIMUM_CONSECUTIVE_ROWS;
  detectorPhase = DETECTOR_PHASE::RECORDING;
}

static void doRecordingRoutine(){
  rowsSinceFeatureStart++;
  if (rowsSinceFeatureStart > (BUFFER_SIZE - 1)){
    capturedLineFeature = LINE_FEATURE::UNKNOWN;
    detectorPhase = DETECTOR_PHASE::CAPTURED;
    if (DEBUG) printRingBufferRows();
    return;
  }
  
  LineSensorBufferRow row = buffer.getNewest();
  if (!lineSensorBufferRowIsFeatureEnd(row)) {
    consecutiveMatchingRows = 0;
    return;
  } 
  consecutiveMatchingRows++;

  if (!(consecutiveMatchingRows >= LINESENSOR_MINIMUM_CONSECUTIVE_ROWS)){
    return;
  }
  capturedLineFeature = linesensorClassify();
  detectorPhase = DETECTOR_PHASE::CAPTURED;
  #if DEBUG
  //if (DEBUG) printRingBufferRows();
  #endif
}

static void doLineSensorSubRoutine(){
  switch (detectorPhase)
  {
  case DETECTOR_PHASE::WATCHING:
    doWatchingRoutine();
    break;
  
  case DETECTOR_PHASE::RECORDING:  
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

  if (currentAverageOdometry >= nextRowAverageOdometry){
    float rowLag = currentAverageOdometry - nextRowAverageOdometry;
    float rowSpacing = currentAverageOdometry - lastRowAverageOdometry;
    linesensorUpdateDerivateError(rowSpacing);
    lastRowAverageOdometry = currentAverageOdometry;

    if (rowLag >= LINESENSOR_DISTANCE_BETWEEN_SCANS_MM){
      nextRowAverageOdometry = currentAverageOdometry + LINESENSOR_DISTANCE_BETWEEN_SCANS_MM;
    } else {
      nextRowAverageOdometry += LINESENSOR_DISTANCE_BETWEEN_SCANS_MM;
    }

    if(detectorPhase != DETECTOR_PHASE::OFF){
      LineSensorBufferRow row = LineSensorBufferRow::fromSensorValues(sensorValues, buffer.getNewest());
      buffer.push(row);
      debugReportRowLag(rowLag);
    }

    doLineSensorSubRoutine();

    /* if (DEBUG) {
      for (int8_t i = SENSOR_COUNT - 1; i >= 0; i--){   // same order as the rows: left → right
        Serial.print(sensorValues[i]);
        Serial.print(' ');
      }
      Serial.println((int) detectorPhase);
    }  */
  }
}