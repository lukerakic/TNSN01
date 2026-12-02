#include "ultrasonic.h"

// Sound travels about 0.343 mm/us. The echo covers the distance twice,
// so 1 mm of distance is about 5.83 us of echo pulse.
#define ULTRASONIC_MICRO_SECONDS_PER_MILLI_METER 5.83f

#define ULTRASONIC_TRIGGER_PULSE_MICRO_SECONDS 10

// If no echo has finished this long after the trigger, the object is out of range.
// The margin covers the delay before the sensor starts the echo pulse.
#define ULTRASONIC_ECHO_START_MARGIN_MICRO_SECONDS 1000
#define ULTRASONIC_ECHO_TIMEOUT_MICRO_SECONDS \
  ((unsigned long)(ULTRASONIC_MAX_DISTANCE_MILLI_METER * ULTRASONIC_MICRO_SECONDS_PER_MILLI_METER) + ULTRASONIC_ECHO_START_MARGIN_MICRO_SECONDS)

static_assert(ULTRASONIC_RELEASE_DISTANCE_MILLI_METER > ULTRASONIC_STOP_DISTANCE_MILLI_METER,
              "release distance must be above stop distance");

// Written by the echo interrupt
static volatile unsigned long echoStartMicroSeconds = 0;
static volatile unsigned long echoDurationMicroSeconds = 0;
static volatile bool echoStarted = false;
static volatile bool echoDone = false;

static unsigned long lastMeasureTimeInMilliSeconds = 0;
static unsigned long triggerTimeInMicroSeconds = 0;
static bool waitingForEcho = false;

// Last measurements, for the running average
static float recentMilliMeter[ULTRASONIC_AVERAGE_COUNT];
static uint8_t recentCount = 0;
static uint8_t recentNextIndex = 0;

static float averageMilliMeter = ULTRASONIC_MAX_DISTANCE_MILLI_METER;
static bool obstacleClose = false;
static uint8_t consecutiveMisses = 0;

// Runs on every edge of ECHO, so twice per measurement:
// the rising edge starts the timer, the falling edge stops it.
static void ultrasonicEchoISR(){
  unsigned long now = micros();
  if (digitalRead(ULTRASONIC_PIN_ECHO) == HIGH){
    echoStartMicroSeconds = now;
    echoStarted = true;
  } else if (echoStarted){
    echoDurationMicroSeconds = now - echoStartMicroSeconds;
    echoStarted = false;
    echoDone = true;
  }
}

void ultrasonicInit(){
  pinMode(ULTRASONIC_PIN_TRIG, OUTPUT);
  digitalWrite(ULTRASONIC_PIN_TRIG, LOW);
  pinMode(ULTRASONIC_PIN_ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(ULTRASONIC_PIN_ECHO), ultrasonicEchoISR, CHANGE);
}

static void ultrasonicTrigger(){
  noInterrupts();
  echoStarted = false;
  echoDone = false;
  interrupts();

  digitalWrite(ULTRASONIC_PIN_TRIG, HIGH);
  delayMicroseconds(ULTRASONIC_TRIGGER_PULSE_MICRO_SECONDS);
  digitalWrite(ULTRASONIC_PIN_TRIG, LOW);

  triggerTimeInMicroSeconds = micros();
  waitingForEcho = true;
}

static void ultrasonicAddMeasurement(float milliMeter){
  consecutiveMisses = 0;
  recentMilliMeter[recentNextIndex] = milliMeter;
  recentNextIndex = (recentNextIndex + 1) % ULTRASONIC_AVERAGE_COUNT;
  if (recentCount < ULTRASONIC_AVERAGE_COUNT) recentCount++;

  float sum = 0;
  for (uint8_t i = 0; i < recentCount; i++) sum += recentMilliMeter[i];
  averageMilliMeter = sum / recentCount;

  if (!obstacleClose && averageMilliMeter < ULTRASONIC_STOP_DISTANCE_MILLI_METER){
    obstacleClose = true;
  } else if (obstacleClose && averageMilliMeter > ULTRASONIC_RELEASE_DISTANCE_MILLI_METER){
    obstacleClose = false;
  }
}

// Out of range (no echo or too far). One miss is ignored; enough in a row
// means nothing is in front, so the old close readings are thrown away.
static void ultrasonicAddMiss(){
  if (consecutiveMisses < ULTRASONIC_MISSES_FOR_NO_OBJECT) consecutiveMisses++;
  if (consecutiveMisses < ULTRASONIC_MISSES_FOR_NO_OBJECT) return;

  recentCount = 0;
  recentNextIndex = 0;
  averageMilliMeter = ULTRASONIC_MAX_DISTANCE_MILLI_METER;
  obstacleClose = false;
}

static void ultrasonicCheckResult(){
  if (!waitingForEcho) return;

  noInterrupts();
  bool done = echoDone;
  unsigned long durationMicroSeconds = echoDurationMicroSeconds;
  interrupts();

  if (done){
    waitingForEcho = false;
    float measuredMilliMeter = durationMicroSeconds / ULTRASONIC_MICRO_SECONDS_PER_MILLI_METER;
    if (measuredMilliMeter <= ULTRASONIC_MAX_DISTANCE_MILLI_METER){
      ultrasonicAddMeasurement(measuredMilliMeter);
    } else {
      ultrasonicAddMiss(); // too far away
    }
  } else if (micros() - triggerTimeInMicroSeconds > ULTRASONIC_ECHO_TIMEOUT_MICRO_SECONDS){
    waitingForEcho = false;
    ultrasonicAddMiss(); // no echo
  }
}

void doUltrasonicRoutine(){
  ultrasonicCheckResult();

  unsigned long now = millis();
  if (now - lastMeasureTimeInMilliSeconds < ULTRASONIC_MEASURE_INTERVAL_MILLI_SECONDS) return;
  lastMeasureTimeInMilliSeconds = now;
  ultrasonicTrigger();
}

float ultrasonicGetDistanceMilliMeter(){
  return averageMilliMeter;
}

bool ultrasonicIsObjectInRange(){
  return recentCount > 0;
}

bool ultrasonicIsObstacleClose(){
  return obstacleClose;
}
