#include "encoder_test.h"

#if ENCODER_TEST
#include "../drive/drive.h"

static void runEncoderTest(){
  const uint8_t PWM_STEPS[] = {10, 15, 20, 30, 40, 60, 80, 100, 130, 160, 180, 200, 215, 230, 245, 255};
  const unsigned long SETTLE_MS  = 400;   // let the speed settle before measuring, and coast after stopping
  const unsigned long MEASURE_MS = 1000;
  const unsigned long PAUSE_MS   = 5000;  // time to carry the robot back

  Serial.println(F("Encoder test start: pwm,vL,vR (mm/s)"));
  for (uint8_t i = 0; i < sizeof(PWM_STEPS); i++){
    uint8_t pwm = PWM_STEPS[i];
    Odometry startDistance = driveGetOdometry();
    writeToLeftMotor(pwm, 0);
    writeToRightMotor(pwm, 0);
    delay(SETTLE_MS);

    Odometry start = driveGetOdometry();
    unsigned long t0 = millis();
    delay(MEASURE_MS);
    Odometry end = driveGetOdometry();
    float dt = (millis() - t0) / 1000.0f;

    motorReset();
    delay(SETTLE_MS);
    Odometry endDistance = driveGetOdometry();
    float vL = (end.leftMotorDistanceMilliMeter  - start.leftMotorDistanceMilliMeter)  / dt;
    float vR = (end.rightMotorDistanceMilliMeter - start.rightMotorDistanceMilliMeter) / dt;
    Serial.print(pwm); Serial.print(',');
    Serial.print(vL);  Serial.print(',');
    Serial.print(vR);
    Serial.print(F(" travelL:")); Serial.print(endDistance.leftMotorDistanceMilliMeter - startDistance.leftMotorDistanceMilliMeter);
    Serial.print(F(" travelR:")); Serial.print(endDistance.rightMotorDistanceMilliMeter - startDistance.rightMotorDistanceMilliMeter);
    Serial.print(F(" dt: "));
    Serial.println(dt);

    delay(PAUSE_MS);
  }
  Serial.println(F("Encoder test done"));
}

bool encoderTestHandleLoop(MODE currentInputState, MODE lastInputState){
  if (currentInputState != MODE::NAVIGATING) return false;
  if (lastInputState != MODE::NAVIGATING) runEncoderTest();
  driveStop();  // after the test: stand still
  return true;
}

#endif
