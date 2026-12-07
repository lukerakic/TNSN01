#include "servos.h"
#include <Servo.h>

enum class SERVO_ID
{
  CLAW,
  ARM,
};

struct ServoStep
{
  SERVO_ID servo;
  uint8_t degrees;
};

static const ServoStep GRAB_AND_LIFT_STEPS[] = {
    {SERVO_ID::ARM, 175}, // claw already rests at SERVO_CLAW_START_ANGLE_DEGREES (50)
    {SERVO_ID::CLAW, 10},
    {SERVO_ID::ARM, 50},
    {SERVO_ID::CLAW, 50},
};
#define GRAB_AND_LIFT_STEP_COUNT (sizeof(GRAB_AND_LIFT_STEPS) / sizeof(GRAB_AND_LIFT_STEPS[0]))
// After the last step there is one more wait so it finishes moving, then it is done.
#define GRAB_AND_LIFT_DONE (GRAB_AND_LIFT_STEP_COUNT + 1)

static Servo claw;
static Servo arm;

static uint8_t grabAndLiftNextStep = GRAB_AND_LIFT_DONE;
static unsigned long grabAndLiftLastStepTimeInMilliSeconds = 0;

void servosInit()
{
  claw.attach(SERVO_PIN_CLAW, SERVO_MIN_PULSE_MICRO_SECONDS, SERVO_MAX_PULSE_MICRO_SECONDS);
  arm.attach(SERVO_PIN_ARM, SERVO_MIN_PULSE_MICRO_SECONDS, SERVO_MAX_PULSE_MICRO_SECONDS);
  claw.write(SERVO_CLAW_START_ANGLE_DEGREES);
  arm.write(SERVO_ARM_START_ANGLE_DEGREES);
}

void servosSetClawAngle(uint8_t degrees)
{
  claw.write(min(degrees, (uint8_t)180));
}

void servosSetArmAngle(uint8_t degrees)
{
  arm.write(min(degrees, (uint8_t)180));
}

void servosSetClawMicroSeconds(uint16_t microSeconds)
{
  claw.writeMicroseconds(microSeconds); // the Servo library clamps to the attach() limits
}

void servosSetArmMicroSeconds(uint16_t microSeconds)
{
  arm.writeMicroseconds(microSeconds);
}

uint16_t servosGetClawMicroSeconds()
{
  return claw.readMicroseconds();
}

uint16_t servosGetArmMicroSeconds()
{
  return arm.readMicroseconds();
}

static void servosDoStep(const ServoStep &step)
{
  if (step.servo == SERVO_ID::CLAW)
  {
    servosSetClawAngle(step.degrees);
  }
  else
  {
    servosSetArmAngle(step.degrees);
  }
}

void servosStartGrabAndLift()
{
  servosDoStep(GRAB_AND_LIFT_STEPS[0]);
  grabAndLiftNextStep = 1;
  grabAndLiftLastStepTimeInMilliSeconds = millis();
}

void doServosGrabAndLiftRoutine()
{
  if (grabAndLiftNextStep >= GRAB_AND_LIFT_DONE)
    return;

  // wait for the servo that moved in the previous step
  const ServoStep &previousStep = GRAB_AND_LIFT_STEPS[grabAndLiftNextStep - 1];
  unsigned long stepMilliSeconds = (previousStep.servo == SERVO_ID::CLAW)
                                       ? SERVO_GRAB_AND_LIFT_CLAW_STEP_MILLI_SECONDS
                                       : SERVO_GRAB_AND_LIFT_ARM_STEP_MILLI_SECONDS;
  if (millis() - grabAndLiftLastStepTimeInMilliSeconds < stepMilliSeconds)
    return;

  grabAndLiftLastStepTimeInMilliSeconds = millis();
  if (grabAndLiftNextStep < GRAB_AND_LIFT_STEP_COUNT)
  {
    servosDoStep(GRAB_AND_LIFT_STEPS[grabAndLiftNextStep]);
  }
  grabAndLiftNextStep++;
}

bool servosIsGrabAndLiftDone()
{
  return grabAndLiftNextStep >= GRAB_AND_LIFT_DONE;
}
