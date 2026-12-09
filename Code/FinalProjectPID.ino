
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

Adafruit_MPU6050 mpu;

// Monster Moto Shield
const int inApin[2] = {7, 4};
const int inBpin[2] = {8, 9};
const int pwmpin[2] = {5, 6};

// PID gains
float Kp = 36.0f;
float Ki = 5.7f;
float Kd = 0.0f;

// Predictive control
const float PREDICTION_TIME = 0.025f;
const float MAX_PREDICTION = 6.0f;

// Motor settings
const int MAX_PWM = 255;
const int MIN_PWM = 25;
const int CONTROL_SIGN = 1;

// Directional drift compensation
const float DRIFT_START_TIME = 0.30f;
const float DRIFT_GAIN = 45.0f;
const float MAX_DRIFT_PWM = 65.0f;
const float DRIFT_MIN_PWM = 25.0f;
const float DRIFT_FILTER_TAU = 0.10f;
const float DRIFT_MAX_ANGLE = 5.0f;
const float DRIFT_MAX_RATE = 25.0f;

float directionTime = 0.0f;
float driftCorrection = 0.0f;
int previousDriveDirection = 0;

// Integral settings
const float INTEGRAL_LIMIT = 35.0f;
const float INTEGRAL_DECAY = 1.5f;

// Adaptive balance point
const bool AUTO_BALANCE = false;
const float BALANCE_LEARN_RATE = 0.08f;
const float MAX_BALANCE_OFFSET = 3.0f;

float balancePoint = 0.0f;

// Safety settings
const float FALL_ANGLE = 35.0f;
const float GRAVITY = 9.80665f;

// Filter settings
const float FILTER_TAU = 0.49f;
const float GYRO_TAU = 0.002f;
const float ANGULAR_ACCEL_TAU = 0.015f;
const float JERK_TAU = 0.05f;

// Timing: approximately 450 Hz
const unsigned long CONTROL_PERIOD = 2222;
const unsigned long PRINT_PERIOD = 100000;

unsigned long lastTime = 0;
unsigned long lastPrint = 0;
unsigned long stableSince = 0;

// Accelerometer variables
float ax = 0.0f;
float ay = 0.0f;
float az = 0.0f;

float previousAx = 0.0f;
float previousAy = 0.0f;
float previousAz = 0.0f;

float jerk = 0.0f;
float accelMagnitude = 0.0f;
float accelTrust = 1.0f;

// Angle variables
float angle = 0.0f;
float accelAngle = 0.0f;
float predictedAngle = 0.0f;

// Gyroscope variables
float gyroRate = 0.0f;
float filteredRate = 0.0f;
float angularAcceleration = 0.0f;

// Calibration
float angleOffset = 0.0f;
float gyroBias = 0.0f;

// Controller variables
float integral = 0.0f;
float totalOutput = 0.0f;
float stability = 0.0f;
float loopFrequency = 450.0f;

bool fallen = false;
bool stable = false;

// ============================================================
// SETUP
// ============================================================

void setup() {

  Serial.begin(250000);

  for (int i = 0; i < 2; i++) {
    pinMode(inApin[i], OUTPUT);
    pinMode(inBpin[i], OUTPUT);
    pinMode(pwmpin[i], OUTPUT);
  }

  motorStop();

  Wire.begin();

  if (!mpu.begin(0x68)) {
    Serial.println("MPU6050 NOT FOUND");

    while (true) {
      motorStop();
    }
  }

  Wire.setClock(400000);

#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif

  mpu.setAccelerometerRange(MPU6050_RANGE_4_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_184_HZ);
  mpu.setSampleRateDivisor(0);

  Serial.println("Hold pendulum upright and stationary");

  delay(2000);

  calibrateIMU();

  Serial.println("Calibration complete");
  Serial.println("450 Hz controller starting");
  Serial.println("Send s to stop motors");

  Serial.println(
    "Ax,Ay,Az,Angle,Predicted,Balance,Gyro,"
    "Jerk,PWM,Drift,DirectionTime,Hz,Enabled"
  );

  Serial.flush();

  lastTime = micros();
  lastPrint = lastTime;
}

// ============================================================
// MAIN LOOP
// ============================================================

void loop() {

  if (Serial.available()) {
    if (Serial.read() == 's') {
      fallen = true;
      motorStop();
    }
  }

  unsigned long now = micros();
  unsigned long elapsed = now - lastTime;

  if (elapsed < CONTROL_PERIOD)
    return;

  lastTime = now;

  float dt = elapsed * 0.000001f;

  loopFrequency += 0.05f *
    ((1.0f / dt) - loopFrequency);

  if (elapsed > 20000UL) {
    fallen = true;
    motorStop();
  }

  // ----------------------------------------------------------
  // 1. Read MPU6050
  // ----------------------------------------------------------

  sensors_event_t a, g, t;

  if (!mpu.getEvent(&a, &g, &t)) {
    fallen = true;
    motorStop();
    return;
  }

#if defined(WIRE_HAS_TIMEOUT)
  if (Wire.getWireTimeoutFlag()) {
    Wire.clearWireTimeoutFlag();
    fallen = true;
    motorStop();
    return;
  }
#endif

  ax = a.acceleration.x;
  ay = a.acceleration.y;
  az = a.acceleration.z;

  // ----------------------------------------------------------
  // 2. Accelerometer angle
  // ----------------------------------------------------------

  accelAngle = atan2f(
    -ax, sqrtf(ay * ay + az * az)
  ) * RAD_TO_DEG - angleOffset;

  accelMagnitude = sqrtf(
    ax * ax + ay * ay + az * az
  );

  float gravityError =
    fabsf(accelMagnitude - GRAVITY);

  accelTrust = constrain(
    1.0f - gravityError / 2.5f,
    0.05f,
    1.0f
  );

  // ----------------------------------------------------------
  // 3. Angular velocity
  // ----------------------------------------------------------

  gyroRate = g.gyro.y * RAD_TO_DEG - gyroBias;

  float previousRate = filteredRate;

  float gyroAlpha = dt / (GYRO_TAU + dt);

  filteredRate += gyroAlpha *
    (gyroRate - filteredRate);

  // ----------------------------------------------------------
  // 4. Angular acceleration
  // ----------------------------------------------------------

  float rawAngularAcceleration =
    (filteredRate - previousRate) / dt;

  float angularAlpha =
    dt / (ANGULAR_ACCEL_TAU + dt);

  angularAcceleration += angularAlpha *
    (rawAngularAcceleration - angularAcceleration);

  // ----------------------------------------------------------
  // 5. Accelerometer jerk
  // ----------------------------------------------------------

  float dax = (ax - previousAx) / dt;
  float day = (ay - previousAy) / dt;
  float daz = (az - previousAz) / dt;

  float rawJerk = sqrtf(
    dax * dax + day * day + daz * daz
  );

  float jerkAlpha = dt / (JERK_TAU + dt);

  jerk += jerkAlpha * (rawJerk - jerk);

  previousAx = ax;
  previousAy = ay;
  previousAz = az;

  // ----------------------------------------------------------
  // 6. Adaptive complementary filter
  // ----------------------------------------------------------

  float gyroAngle = angle + gyroRate * dt;

  float accelWeight =
    (dt / (FILTER_TAU + dt)) * accelTrust;

  angle = gyroAngle +
    accelWeight * (accelAngle - gyroAngle);

  // ----------------------------------------------------------
  // 7. Predict future pendulum angle
  // ----------------------------------------------------------

  float prediction =
      filteredRate * PREDICTION_TIME
    + 0.5f * angularAcceleration
    * PREDICTION_TIME * PREDICTION_TIME;

  prediction = constrain(
    prediction,
    -MAX_PREDICTION,
    MAX_PREDICTION
  );

  predictedAngle = angle + prediction;

  // ----------------------------------------------------------
  // 8. Safety cutoff
  // ----------------------------------------------------------

  if (!isfinite(angle) ||
      !isfinite(gyroRate) ||
      !isfinite(jerk) ||
      !isfinite(predictedAngle) ||
      fabsf(angle) > FALL_ANGLE) {

    fallen = true;
    motorStop();
  }

  // ----------------------------------------------------------
  // 9. Stability detection
  // ----------------------------------------------------------

  stability =
      fabsf(filteredRate)
    + 0.02f * fabsf(angularAcceleration)
    + 0.1f * jerk;

  stable =
      fabsf(filteredRate) < 3.0f
    && fabsf(angularAcceleration) < 30.0f
    && jerk < 5.0f
    && fabsf(angle - balancePoint) < 1.5f
    && fabsf(totalOutput) < 35.0f
    && accelTrust > 0.9f
    && !fallen;

  // ----------------------------------------------------------
  // 10. Optional adaptive balance point
  // ----------------------------------------------------------

  if (AUTO_BALANCE && stable) {

    if (stableSince == 0)
      stableSince = now;

    if (now - stableSince >= 500000UL) {

      balancePoint += BALANCE_LEARN_RATE *
        (angle - balancePoint) * dt;

      balancePoint = constrain(
        balancePoint,
        -MAX_BALANCE_OFFSET,
        MAX_BALANCE_OFFSET
      );
    }

  } else {
    stableSince = 0;
  }

  // ----------------------------------------------------------
  // 11. Directional drift detection
  // ----------------------------------------------------------

  if (!fallen) {

    int currentDirection = 0;

    if (totalOutput > DRIFT_MIN_PWM)
      currentDirection = 1;

    else if (totalOutput < -DRIFT_MIN_PWM)
      currentDirection = -1;

    if (currentDirection != 0) {

      if (currentDirection == previousDriveDirection) {

        directionTime += dt;

      } else {

        directionTime = 0.0f;
        previousDriveDirection = currentDirection;
      }

    } else {

      directionTime = max(
        0.0f,
        directionTime - 2.0f * dt
      );

      if (directionTime == 0.0f)
        previousDriveDirection = 0;
    }

    directionTime = min(directionTime, 3.0f);

    float targetDrift = 0.0f;

    if (directionTime > DRIFT_START_TIME) {

      float driftAmount =
        DRIFT_GAIN *
        (directionTime - DRIFT_START_TIME);

      driftAmount = constrain(
        driftAmount,
        0.0f,
        MAX_DRIFT_PWM
      );

      targetDrift =
        -previousDriveDirection *
        CONTROL_SIGN *
        driftAmount;
    }

    float driftAlpha =
      dt / (DRIFT_FILTER_TAU + dt);

    driftCorrection += driftAlpha *
      (targetDrift - driftCorrection);
  }

  // ----------------------------------------------------------
  // 12. Predictive PID controller
  // ----------------------------------------------------------

  if (!fallen) {

    float error = balancePoint - angle;

    float predictedError =
      balancePoint - predictedAngle;

    float P = Kp * predictedError;
    float D = -Kd * filteredRate;

    // Gradually remove accumulated integral error
    integral *= max(
      0.0f,
      1.0f - INTEGRAL_DECAY * dt
    );

    // Only accumulate integral near upright
    if (fabsf(error) < 4.0f &&
        fabsf(filteredRate) < 20.0f &&
        directionTime < DRIFT_START_TIME) {

      float nextIntegral = constrain(
        integral + Ki * error * dt,
        -INTEGRAL_LIMIT,
        INTEGRAL_LIMIT
      );

      float proposedOutput =
        P + nextIntegral + D;

      if (fabsf(proposedOutput) <= MAX_PWM ||
          (proposedOutput > MAX_PWM && error < 0) ||
          (proposedOutput < -MAX_PWM && error > 0)) {

        integral = nextIntegral;
      }
    }

    // Reduce drift correction as the pendulum falls
    float anglePriority = constrain(
      1.0f - fabsf(predictedError) /
      DRIFT_MAX_ANGLE,
      0.0f,
      1.0f
    );

    float ratePriority = constrain(
      1.0f - fabsf(filteredRate) /
      DRIFT_MAX_RATE,
      0.0f,
      1.0f
    );

    float activeDrift =
      driftCorrection *
      anglePriority *
      ratePriority;

    // Balance control always has priority
    totalOutput = constrain(
      P + integral + D + activeDrift,
      -(float)MAX_PWM,
      (float)MAX_PWM
    );

    totalOutput = driveMotors(
      CONTROL_SIGN * totalOutput
    );

  } else {

    integral = 0.0f;
    totalOutput = 0.0f;
    driftCorrection = 0.0f;
    directionTime = 0.0f;
    previousDriveDirection = 0;

    motorStop();
  }

  // ----------------------------------------------------------
  // 13. Serial telemetry
  // ----------------------------------------------------------

  if (now - lastPrint >= PRINT_PERIOD) {

    lastPrint = now;

    printTelemetry();
  }
}

// ============================================================
// SERIAL TELEMETRY
// ============================================================

void printTelemetry() {

  // Compact integer telemetry to reduce processing time.
  // Acceleration, angles and time are scaled by 100.
  // Gyroscope and jerk are scaled by 10.

  if (Serial.availableForWrite() < 60)
    return;

  Serial.print((int)(ax * 100));
  Serial.print(',');

  Serial.print((int)(ay * 100));
  Serial.print(',');

  Serial.print((int)(az * 100));
  Serial.print(',');

  Serial.print((int)(angle * 100));
  Serial.print(',');

  Serial.print((int)(predictedAngle * 100));
  Serial.print(',');

  Serial.print((int)(balancePoint * 100));
  Serial.print(',');

  Serial.print((long)(filteredRate * 10));
  Serial.print(',');

  Serial.print((long)(jerk * 10));
  Serial.print(',');

  Serial.print((int)totalOutput);
  Serial.print(',');

  Serial.print((int)driftCorrection);
  Serial.print(',');

  Serial.print((int)(directionTime * 100));
  Serial.print(',');

  Serial.print((int)loopFrequency);
  Serial.print(',');

  Serial.println(fallen ? 0 : 1);
}

// ============================================================
// CALIBRATION
// ============================================================

void calibrateIMU() {

  sensors_event_t a, g, t;

  const int samples = 400;

  for (int i = 0; i < samples; i++) {

    if (!mpu.getEvent(&a, &g, &t)) {
      motorStop();
      Serial.println("Calibration failed");

      while (true) {}
    }

    angleOffset += atan2f(
      -a.acceleration.x,
      sqrtf(a.acceleration.y * a.acceleration.y +
            a.acceleration.z * a.acceleration.z)
    ) * RAD_TO_DEG;

    gyroBias += g.gyro.y * RAD_TO_DEG;

    delay(3);
  }

  angleOffset /= samples;
  gyroBias /= samples;

  previousAx = a.acceleration.x;
  previousAy = a.acceleration.y;
  previousAz = a.acceleration.z;

  angle = 0.0f;
  filteredRate = 0.0f;
  angularAcceleration = 0.0f;
  balancePoint = 0.0f;
  jerk = 0.0f;

  integral = 0.0f;
  driftCorrection = 0.0f;
  directionTime = 0.0f;
}

// ============================================================
// MOTOR CONTROL
// ============================================================

int driveMotors(float output) {

  float magnitude = fabsf(output);

  if (magnitude < 1.0f) {
    motorStop();
    return 0;
  }

  float compensation =
    MIN_PWM * magnitude / (magnitude + 10.0f);

  int pwm = constrain(
    (int)roundf(magnitude + compensation),
    0, MAX_PWM
  );

  static int previousDirection = 0;

  int direction = output > 0 ? 1 : -1;

  if (direction != previousDirection) {

    for (int i = 0; i < 2; i++) {
      analogWrite(pwmpin[i], 0);
    }

    previousDirection = direction;
  }

  for (int i = 0; i < 2; i++) {

    digitalWrite(
      inApin[i],
      direction > 0 ? HIGH : LOW
    );

    digitalWrite(
      inBpin[i],
      direction > 0 ? LOW : HIGH
    );

    analogWrite(pwmpin[i], pwm);
  }

  return direction * pwm;
}

void motorStop() {

  for (int i = 0; i < 2; i++) {

    analogWrite(pwmpin[i], 0);

    digitalWrite(inApin[i], LOW);
    digitalWrite(inBpin[i], LOW);
  }
}
