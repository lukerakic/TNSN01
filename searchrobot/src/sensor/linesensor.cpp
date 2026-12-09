
#include "linesensor.h"
#include "linesensorevidencerow.h"
#include "../utils/ringbuffer.h"
#include "../drive/drive.h"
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

static const uint8_t SENSOR_PINS[SENSOR_COUNT] = {A5, A4, A3, A2, A1, A0};

// Reading and calibration do the same math as the Pololu QTRSensors library
// (analog sensors, QTRReadMode::On, no emitter pin), which this code replaces.
#define SAMPLES_PER_SENSOR 4
#define ANALOG_MAX_VALUE 1023
#define CALIBRATED_MAX_VALUE 1000
#define CALIBRATION_READS_PER_CALL 10
#define LINE_SEEN_ABOVE 200 // a calibrated value above this means the line is under that sensor
#define NOISE_BELOW 50      // calibrated values up to this are left out of the position average
#define POSITION_MAX ((SENSOR_COUNT - 1) * 1000)
static_assert(SAMPLES_PER_SENSOR * ANALOG_MAX_VALUE <= UINT16_MAX, "raw sample sum must fit in uint16_t");

static uint16_t calibrationMinimum[SENSOR_COUNT];
static uint16_t calibrationMaximum[SENSOR_COUNT];
static uint16_t lastSeenPosition = 0;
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

// Same math as QTRSensors::readPrivate (analog): rounded average of SAMPLES_PER_SENSOR readings.
static void linesensorReadRaw(uint16_t* values){
  for (uint8_t i = 0; i < SENSOR_COUNT; i++) values[i] = 0;
  for (uint8_t sample = 0; sample < SAMPLES_PER_SENSOR; sample++){
    for (uint8_t i = 0; i < SENSOR_COUNT; i++) values[i] += analogRead(SENSOR_PINS[i]);
  }
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    values[i] = (values[i] + SAMPLES_PER_SENSOR / 2) / SAMPLES_PER_SENSOR;
  }
}

// Same math as QTRSensors::readCalibrated: 0 at the calibrated minimum, CALIBRATED_MAX_VALUE at the maximum.
static void linesensorReadCalibrated(uint16_t* values){
  linesensorReadRaw(values);
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    uint16_t denominator = calibrationMaximum[i] - calibrationMinimum[i];
    int16_t value = 0;
    if (denominator != 0){
      value = (((int32_t)values[i]) - calibrationMinimum[i]) * CALIBRATED_MAX_VALUE / denominator;
    }
    if (value < 0) value = 0;
    else if (value > CALIBRATED_MAX_VALUE) value = CALIBRATED_MAX_VALUE;
    values[i] = value;
  }
}

// Same math as QTRSensors::readLinePrivate for a black line: weighted average, 0..POSITION_MAX.
// When no sensor sees the line, returns the edge on the side where it was last seen.
static uint16_t linesensorReadLineBlack(uint16_t* values){
  linesensorReadCalibrated(values);
  bool isLineSeen = false;
  uint32_t weightedSum = 0;
  uint16_t sum = 0;
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    uint16_t value = values[i];
    if (value > LINE_SEEN_ABOVE) isLineSeen = true;
    if (value > NOISE_BELOW){
      weightedSum += (uint32_t)value * (i * 1000);
      sum += value;
    }
  }
  if (!isLineSeen) return (lastSeenPosition < POSITION_MAX / 2) ? 0 : POSITION_MAX;
  lastSeenPosition = weightedSum / sum;
  return lastSeenPosition;
}

void linesensorLoadCalibration(){
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    calibrationMinimum[i] = CALIBRATION_MIN[i];
    calibrationMaximum[i] = CALIBRATION_MAX[i];
  }
  DEBUG_PRINTLN(F("Loaded saved calibration for terrain "), F(TERRAIN_NAME));
}

void linesensorStartCalibration(){
  // Clear the loaded values so the sweep starts from scratch (as QTRSensors::resetCalibration).
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    calibrationMaximum[i] = 0;
    calibrationMinimum[i] = ANALOG_MAX_VALUE;
  }
}

// Same math as QTRSensors::calibrateOnOrOff: a limit only moves when all
// CALIBRATION_READS_PER_CALL readings in this call were past it, so single noisy readings are ignored.
void linesensorCalibrate() {
  uint16_t values[SENSOR_COUNT];
  uint16_t highestThisCall[SENSOR_COUNT];
  uint16_t lowestThisCall[SENSOR_COUNT];
  for (uint8_t read = 0; read < CALIBRATION_READS_PER_CALL; read++){
    linesensorReadRaw(values);
    for (uint8_t i = 0; i < SENSOR_COUNT; i++){
      if (read == 0 || values[i] > highestThisCall[i]) highestThisCall[i] = values[i];
      if (read == 0 || values[i] < lowestThisCall[i]) lowestThisCall[i] = values[i];
    }
  }
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    if (lowestThisCall[i] > calibrationMaximum[i]) calibrationMaximum[i] = lowestThisCall[i];
    if (highestThisCall[i] < calibrationMinimum[i]) calibrationMinimum[i] = highestThisCall[i];
  }
}

static void linesensorPrintArray(const __FlashStringHelper* name, const uint16_t* values){
  DEBUG_PRINT(F("static const uint16_t "), name, F("[SENSOR_COUNT] = {"));
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    DEBUG_PRINT(values[i]);
    if (i < SENSOR_COUNT - 1) DEBUG_PRINT(F(", "));
  }
  DEBUG_PRINTLN(F("};"));
}

void linesensorPrintCalibration(){
  // Same format as the arrays at the top of this file, ready to paste.
  linesensorPrintArray(F("CALIBRATION_MIN"), calibrationMinimum);
  linesensorPrintArray(F("CALIBRATION_MAX"), calibrationMaximum);
}

static void printRingBufferRows(){
  DEBUG_PRINTLN(F("event:capture,feature:"), lineFeatureToString(capturedLineFeature), F(",rows:"), buffer.size(), F(",rowsSinceFeatureStart:"), rowsSinceFeatureStart);
  for (uint8_t i = 0; i < buffer.size(); i++){
    DEBUG_PRINT(i, ' ');
    buffer.getElementAtIndexBeforeNewest(i).print(Serial);
    DEBUG_PRINTLN();
  }
}

static void linesensorUpdatePosition(){
  position = linesensorReadLineBlack(sensorValues);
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

// noinline: otherwise the compiler (LTO) copies the switch into every call site, which costs flash.
__attribute__((noinline)) const __FlashStringHelper* lineFeatureToString(LINE_FEATURE feature){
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

bool linesensorAnyIsDark(){
  for (uint8_t i = 0; i < SENSOR_COUNT; i++){
    if (sensorValues[i] > DARK_ABOVE) return true;
  }
  return false;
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
    if (DEBUG_MESSAGES) printRingBufferRows();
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
  }
}