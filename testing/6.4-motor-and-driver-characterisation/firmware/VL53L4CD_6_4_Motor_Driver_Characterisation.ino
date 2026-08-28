#include <Arduino.h>
#include <Wire.h>
#include <vl53l4cd_class.h>
#include <math.h>

// ============================================================
// Section 6.4 - Motor-driver command characterisation
// ESP32-WROOM-32E + BTS7960 + JGA25-370 + VL53L4CD
//
// This program characterises PWM command versus measured cart motion.
// It is NOT a motor-force calibration.
// ============================================================

// VL53L4CD connections.
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int XSHUT_PIN = -1;

// BTS7960 connections.
constexpr uint8_t RPWM_PIN = 25;
constexpr uint8_t LPWM_PIN = 26;
constexpr uint8_t R_EN_PIN = 27;
constexpr uint8_t L_EN_PIN = 14;

constexpr uint32_t PWM_FREQUENCY_HZ = 20000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8;

// Sensor: nominal 50 Hz.
constexpr uint32_t TIMING_BUDGET_MS = 20;
constexpr uint32_t INTER_MEASUREMENT_MS = 0;
constexpr uint32_t SENSOR_TIMEOUT_MS = 200;
constexpr uint32_t SENSOR_POLL_INTERVAL_US = 2000;
constexpr uint8_t MAX_CONSECUTIVE_I2C_ERRORS = 3;

// Section 6.3 calibration.
constexpr float CENTRE_MM = 67.01f;
constexpr float SOFT_MIN_MM = 42.0f;
constexpr float SOFT_MAX_MM = 93.0f;

// Test pulse and acquisition windows.
constexpr uint32_t PULSE_DURATION_MS = 150;
constexpr uint8_t PRE_SAMPLES_REQUIRED = 15;   // approximately 0.30 s
constexpr uint8_t POST_SAMPLES_REQUIRED = 25; // approximately 0.50 s
constexpr uint32_t COOLDOWN_MS = 800;

// A repeatable net displacement of at least 3 mm is counted as a start.
constexpr float START_DISPLACEMENT_THRESHOLD_MM = 3.0f;

// Automatic re-centring. RPWM decreases sensor distance and LPWM increases it.
// This direction mapping was manually confirmed before this program was used.
constexpr float CENTRE_TOLERANCE_MM = 1.5f;
constexpr float CENTRE_RESTART_TOLERANCE_MM = 2.5f;
constexpr uint8_t CENTRE_STABLE_SAMPLES = 8;
constexpr uint32_t CENTRE_TIMEOUT_MS = 7000;
constexpr uint32_t CENTRE_SETTLE_MS = 500;
constexpr uint8_t RETURN_MIN_PWM = 80;
constexpr uint8_t RETURN_MAX_PWM = 90;
constexpr float RETURN_PWM_PER_MM = 0.70f;
constexpr uint32_t DIRECTION_CHANGE_DEADTIME_MS = 20;

// Official automatic sweep: each channel is tested three times at each PWM.
constexpr uint8_t PWM_LEVELS[] = {50, 60, 70, 75, 80, 90};
constexpr uint8_t PWM_LEVEL_COUNT = sizeof(PWM_LEVELS) / sizeof(PWM_LEVELS[0]);
constexpr uint8_t REPEATS_PER_CONDITION = 3;
constexpr uint16_t TOTAL_SWEEP_TESTS =
    PWM_LEVEL_COUNT * 2 * REPEATS_PER_CONDITION;

constexpr float POSITION_FILTER_ALPHA = 0.50f;
constexpr float VELOCITY_FILTER_ALPHA = 0.70f;

VL53L4CD tof(&Wire, XSHUT_PIN);

enum class State : uint8_t {
  IDLE,
  CENTRING,
  CENTRE_SETTLE,
  PRE,
  PULSE,
  POST,
  COOLDOWN
};

enum class CentrePurpose : uint8_t {
  MANUAL_ONLY,
  BEFORE_TEST,
  AFTER_SINGLE_TEST,
  FINAL_SWEEP_RETURN
};

struct SweepAggregate {
  uint8_t attempts = 0;
  uint8_t successfulStarts = 0;
  double signedDeltaSumMm = 0.0;
  double absoluteDeltaSumMm = 0.0;
  double peakVelocitySumMmS = 0.0;

  void reset()
  {
    attempts = 0;
    successfulStarts = 0;
    signedDeltaSumMm = 0.0;
    absoluteDeltaSumMm = 0.0;
    peakVelocitySumMmS = 0.0;
  }
};

State state = State::IDLE;
CentrePurpose centrePurpose = CentrePurpose::MANUAL_ONLY;

bool motorRunning = false;
char activeMotorChannel = '-';
uint8_t activeMotorPwm = 0;

bool sweepActive = false;
bool singleTestActive = false;
uint16_t sweepConditionIndex = 0;

char requestedChannel = '-';
uint8_t requestedPwm = 0;
uint8_t requestedRepeat = 0;
uint32_t testId = 0;

uint32_t stateStartMs = 0;
uint32_t pulseStartMs = 0;
uint32_t testStartUs = 0;
uint32_t testLastSampleUs = 0;
uint32_t lastSensorDataMs = 0;
uint32_t latestValidDistanceMs = 0;
uint32_t lastCentreReportMs = 0;
uint32_t lastSensorPollUs = 0;
uint32_t totalI2cWarnings = 0;
uint8_t consecutiveI2cErrors = 0;

bool latestDistanceValid = false;
float latestFilteredDistanceMm = 0.0f;

uint16_t medianWindow[3] = {0, 0, 0};
uint8_t medianCount = 0;
uint8_t medianWriteIndex = 0;
bool positionFilterInitialised = false;
bool velocityFilterInitialised = false;
float previousFilteredDistanceMm = 0.0f;
float filteredDistanceMm = 0.0f;
float filteredVelocityMmS = 0.0f;
uint32_t lastValidPositionUs = 0;

uint32_t testSampleNumber = 0;
uint8_t preSampleCount = 0;
uint8_t postSampleCount = 0;
double preDistanceSumMm = 0.0;
double postDistanceSumMm = 0.0;
float preMeanDistanceMm = 0.0f;
float minimumObservedMm = 0.0f;
float maximumObservedMm = 0.0f;
double pulseVelocitySumMmS = 0.0;
uint16_t pulseVelocityCount = 0;
float maximumAbsolutePulseVelocityMmS = 0.0f;

uint8_t centreStableSampleCount = 0;

SweepAggregate sweepResults[2][PWM_LEVEL_COUNT];
String serialLine;

const char *stateName(State value)
{
  switch (value) {
    case State::CENTRING: return "CENTRING";
    case State::CENTRE_SETTLE: return "CENTRE_SETTLE";
    case State::PRE: return "PRE";
    case State::PULSE: return "PULSE";
    case State::POST: return "POST";
    case State::COOLDOWN: return "COOLDOWN";
    default: return "IDLE";
  }
}

int channelIndex(char channel)
{
  return (channel == 'R') ? 0 : 1;
}

const char *channelName(char channel)
{
  return (channel == 'R') ? "RPWM" : "LPWM";
}

void disableMotor()
{
  ledcWrite(RPWM_PIN, 0);
  ledcWrite(LPWM_PIN, 0);
  digitalWrite(R_EN_PIN, LOW);
  digitalWrite(L_EN_PIN, LOW);
  motorRunning = false;
  activeMotorChannel = '-';
  activeMotorPwm = 0;
}

void commandMotor(char channel, uint8_t pwm)
{
  if (channel != 'R' && channel != 'L') {
    disableMotor();
    return;
  }

  if (motorRunning && activeMotorChannel != channel) {
    disableMotor();
    delay(DIRECTION_CHANGE_DEADTIME_MS);
  }

  digitalWrite(R_EN_PIN, HIGH);
  digitalWrite(L_EN_PIN, HIGH);

  if (channel == 'R') {
    ledcWrite(LPWM_PIN, 0);
    ledcWrite(RPWM_PIN, pwm);
  } else {
    ledcWrite(RPWM_PIN, 0);
    ledcWrite(LPWM_PIN, pwm);
  }

  motorRunning = true;
  activeMotorChannel = channel;
  activeMotorPwm = pwm;
}

float updateMedianFilter(uint16_t value)
{
  medianWindow[medianWriteIndex] = value;
  medianWriteIndex = (medianWriteIndex + 1) % 3;
  if (medianCount < 3) medianCount++;

  if (medianCount == 1) return static_cast<float>(medianWindow[0]);
  if (medianCount == 2) {
    return 0.5f * (medianWindow[0] + medianWindow[1]);
  }

  uint16_t a = medianWindow[0];
  uint16_t b = medianWindow[1];
  uint16_t c = medianWindow[2];
  if (a > b) { const uint16_t t = a; a = b; b = t; }
  if (b > c) { const uint16_t t = b; b = c; c = t; }
  if (a > b) { const uint16_t t = a; a = b; b = t; }
  return static_cast<float>(b);
}

void updateFilters(uint16_t rawDistanceMm, uint32_t nowUs)
{
  const float medianDistanceMm = updateMedianFilter(rawDistanceMm);

  if (!positionFilterInitialised) {
    filteredDistanceMm = medianDistanceMm;
    previousFilteredDistanceMm = filteredDistanceMm;
    positionFilterInitialised = true;
  } else {
    previousFilteredDistanceMm = filteredDistanceMm;
    filteredDistanceMm =
        POSITION_FILTER_ALPHA * filteredDistanceMm
        + (1.0f - POSITION_FILTER_ALPHA) * medianDistanceMm;
  }

  float velocityUnfilteredMmS = 0.0f;
  if (lastValidPositionUs != 0) {
    const float dtS = (nowUs - lastValidPositionUs) * 1.0e-6f;
    if (dtS > 0.0f) {
      velocityUnfilteredMmS =
          (filteredDistanceMm - previousFilteredDistanceMm) / dtS;
    }

    if (!velocityFilterInitialised) {
      filteredVelocityMmS = velocityUnfilteredMmS;
      velocityFilterInitialised = true;
    } else {
      filteredVelocityMmS =
          VELOCITY_FILTER_ALPHA * filteredVelocityMmS
          + (1.0f - VELOCITY_FILTER_ALPHA) * velocityUnfilteredMmS;
    }
  } else {
    filteredVelocityMmS = 0.0f;
  }
  lastValidPositionUs = nowUs;
}

void resetTestStatistics()
{
  testSampleNumber = 0;
  testLastSampleUs = 0;
  preSampleCount = 0;
  postSampleCount = 0;
  preDistanceSumMm = 0.0;
  postDistanceSumMm = 0.0;
  preMeanDistanceMm = 0.0f;
  minimumObservedMm = 0.0f;
  maximumObservedMm = 0.0f;
  pulseVelocitySumMmS = 0.0;
  pulseVelocityCount = 0;
  maximumAbsolutePulseVelocityMmS = 0.0f;
}

void resetSweepStatistics()
{
  for (uint8_t direction = 0; direction < 2; direction++) {
    for (uint8_t pwmIndex = 0; pwmIndex < PWM_LEVEL_COUNT; pwmIndex++) {
      sweepResults[direction][pwmIndex].reset();
    }
  }
}

void printCsvHeader()
{
  Serial.println(
      "test_id,repeat,channel,pwm,phase,time_us,dt_us,raw_mm,"
      "filtered_mm,centre_displacement_mm,filtered_velocity_mm_s,"
      "rpwm,lpwm,range_status");
}

void printCsvRow(uint32_t nowUs, uint16_t rawDistanceMm,
                 uint8_t rangeStatus)
{
  testSampleNumber++;
  const uint32_t relativeTimeUs = nowUs - testStartUs;
  const uint32_t dtUs =
      (testLastSampleUs == 0) ? 0 : nowUs - testLastSampleUs;
  testLastSampleUs = nowUs;

  Serial.print(testId);
  Serial.print(',');
  Serial.print(requestedRepeat);
  Serial.print(',');
  Serial.print(channelName(requestedChannel));
  Serial.print(',');
  Serial.print(requestedPwm);
  Serial.print(',');
  Serial.print(stateName(state));
  Serial.print(',');
  Serial.print(relativeTimeUs);
  Serial.print(',');
  Serial.print(dtUs);
  Serial.print(',');
  Serial.print(rawDistanceMm);
  Serial.print(',');
  Serial.print(filteredDistanceMm, 3);
  Serial.print(',');
  Serial.print(filteredDistanceMm - CENTRE_MM, 3);
  Serial.print(',');
  Serial.print(filteredVelocityMmS, 3);
  Serial.print(',');
  Serial.print((motorRunning && activeMotorChannel == 'R')
                   ? activeMotorPwm : 0);
  Serial.print(',');
  Serial.print((motorRunning && activeMotorChannel == 'L')
                   ? activeMotorPwm : 0);
  Serial.print(',');
  Serial.println(rangeStatus);
}

void returnToIdle()
{
  disableMotor();
  state = State::IDLE;
  sweepActive = false;
  singleTestActive = false;
  requestedChannel = '-';
  requestedPwm = 0;
  requestedRepeat = 0;
}

void abortAll(const char *reason)
{
  disableMotor();
  Serial.print("# ABORTED,state=");
  Serial.print(stateName(state));
  Serial.print(",reason=");
  Serial.print(reason);
  Serial.print(",i2c_warnings=");
  Serial.print(totalI2cWarnings);
  if (latestDistanceValid) {
    Serial.print(",distance_mm=");
    Serial.print(latestFilteredDistanceMm, 3);
  }
  Serial.println();
  returnToIdle();
  Serial.println("# Inspect the mechanism before restarting.");
}

void registerSensorBusError(const char *stage, uint8_t code)
{
  totalI2cWarnings++;
  if (consecutiveI2cErrors < 255) consecutiveI2cErrors++;

  // Report the first few errors immediately, then rate-limit persistent
  // warnings so a disconnected sensor cannot flood the serial monitor.
  if (consecutiveI2cErrors <= MAX_CONSECUTIVE_I2C_ERRORS
      || totalI2cWarnings % 50 == 0) {
    Serial.print("# SENSOR_BUS_WARNING,stage=");
    Serial.print(stage);
    Serial.print(",code=");
    Serial.print(code);
    Serial.print(",consecutive=");
    Serial.print(consecutiveI2cErrors);
    Serial.print(",total=");
    Serial.print(totalI2cWarnings);
    Serial.print(",state=");
    Serial.print(stateName(state));
    Serial.print(",motor_channel=");
    Serial.print(activeMotorChannel);
    Serial.print(",motor_pwm=");
    Serial.println(activeMotorPwm);
  }

  if (consecutiveI2cErrors >= MAX_CONSECUTIVE_I2C_ERRORS
      && (state != State::IDLE || motorRunning)) {
    abortAll("persistent_sensor_bus_error");
  }
}

void printSweepSummary()
{
  Serial.println("# SWEEP_SUMMARY_BEGIN");
  for (uint8_t direction = 0; direction < 2; direction++) {
    const char channel = (direction == 0) ? 'R' : 'L';
    for (uint8_t pwmIndex = 0; pwmIndex < PWM_LEVEL_COUNT; pwmIndex++) {
      const SweepAggregate &result = sweepResults[direction][pwmIndex];
      const double attempts = result.attempts;

      Serial.print("# SWEEP_RESULT,channel=");
      Serial.print(channelName(channel));
      Serial.print(",pwm=");
      Serial.print(PWM_LEVELS[pwmIndex]);
      Serial.print(",successful_starts=");
      Serial.print(result.successfulStarts);
      Serial.print(",attempts=");
      Serial.print(result.attempts);
      Serial.print(",start_percent=");
      Serial.print(attempts > 0.0
                       ? 100.0 * result.successfulStarts / attempts
                       : 0.0,
                   1);
      Serial.print(",mean_signed_delta_mm=");
      Serial.print(attempts > 0.0
                       ? result.signedDeltaSumMm / attempts
                       : 0.0,
                   3);
      Serial.print(",mean_abs_delta_mm=");
      Serial.print(attempts > 0.0
                       ? result.absoluteDeltaSumMm / attempts
                       : 0.0,
                   3);
      Serial.print(",mean_peak_velocity_mm_s=");
      Serial.println(attempts > 0.0
                         ? result.peakVelocitySumMmS / attempts
                         : 0.0,
                     3);
    }
  }
  Serial.println("# SWEEP_SUMMARY_END");
  Serial.print("# SWEEP_COMPLETE,tests=36,final_position=centred,i2c_warnings=");
  Serial.println(totalI2cWarnings);
}

bool validRequestedPwm(int pwm)
{
  return pwm >= PWM_LEVELS[0]
      && pwm <= PWM_LEVELS[PWM_LEVEL_COUNT - 1];
}

void loadSweepCondition(uint16_t conditionIndex)
{
  const uint8_t testsPerRepeat = PWM_LEVEL_COUNT * 2;
  requestedRepeat = conditionIndex / testsPerRepeat + 1;
  const uint8_t withinRepeat = conditionIndex % testsPerRepeat;
  const uint8_t pwmIndex = withinRepeat / 2;
  const uint8_t directionIndex = withinRepeat % 2;
  requestedPwm = PWM_LEVELS[pwmIndex];
  requestedChannel = (directionIndex == 0) ? 'R' : 'L';
}

void beginCentring(CentrePurpose purpose)
{
  if (!latestDistanceValid
      || millis() - latestValidDistanceMs > SENSOR_TIMEOUT_MS) {
    abortAll("no_recent_valid_distance");
    return;
  }

  if (latestFilteredDistanceMm <= SOFT_MIN_MM
      || latestFilteredDistanceMm >= SOFT_MAX_MM) {
    abortAll("outside_software_limits_before_centring");
    return;
  }

  disableMotor();
  centrePurpose = purpose;
  centreStableSampleCount = 0;
  state = State::CENTRING;
  stateStartMs = millis();
  lastCentreReportMs = 0;

  Serial.print("# CENTRING_STARTED,target_mm=");
  Serial.print(CENTRE_MM, 2);
  Serial.print(",current_mm=");
  Serial.println(latestFilteredDistanceMm, 2);
}

void beginTestAcquisition()
{
  resetTestStatistics();
  testId++;
  testStartUs = micros();
  state = State::PRE;
  stateStartMs = millis();

  Serial.print("# TEST_REQUESTED,test_id=");
  Serial.print(testId);
  Serial.print(",repeat=");
  Serial.print(requestedRepeat);
  Serial.print(",channel=");
  Serial.print(channelName(requestedChannel));
  Serial.print(",pwm=");
  Serial.print(requestedPwm);
  Serial.print(",pulse_ms=");
  Serial.println(PULSE_DURATION_MS);
  printCsvHeader();
}

void startAutomaticSweep()
{
  if (state != State::IDLE) {
    Serial.println("# COMMAND_REJECTED,reason=system_busy");
    return;
  }
  if (!latestDistanceValid
      || millis() - latestValidDistanceMs > SENSOR_TIMEOUT_MS) {
    Serial.println("# COMMAND_REJECTED,reason=no_recent_valid_distance");
    return;
  }

  resetSweepStatistics();
  totalI2cWarnings = 0;
  consecutiveI2cErrors = 0;
  sweepActive = true;
  singleTestActive = false;
  sweepConditionIndex = 0;
  loadSweepCondition(sweepConditionIndex);

  Serial.print("# SWEEP_STARTED,total_tests=");
  Serial.print(TOTAL_SWEEP_TESTS);
  Serial.print(",pulse_ms=");
  Serial.print(PULSE_DURATION_MS);
  Serial.print(",centre_mm=");
  Serial.println(CENTRE_MM, 2);
  beginCentring(CentrePurpose::BEFORE_TEST);
}

void startSingleTest(char channel, uint8_t pwm)
{
  if (state != State::IDLE) {
    Serial.println("# COMMAND_REJECTED,reason=system_busy");
    return;
  }
  if (!validRequestedPwm(pwm)) {
    Serial.println("# COMMAND_REJECTED,reason=pwm_out_of_range,allowed=50-90");
    return;
  }

  requestedChannel = channel;
  requestedPwm = pwm;
  requestedRepeat = 1;
  sweepActive = false;
  singleTestActive = true;
  beginCentring(CentrePurpose::BEFORE_TEST);
}

void finishTest()
{
  disableMotor();

  const float postMeanDistanceMm =
      (postSampleCount > 0)
          ? static_cast<float>(postDistanceSumMm / postSampleCount)
          : preMeanDistanceMm;
  const float signedDeltaMm = postMeanDistanceMm - preMeanDistanceMm;

  const float negativeExcursionMm = minimumObservedMm - preMeanDistanceMm;
  const float positiveExcursionMm = maximumObservedMm - preMeanDistanceMm;
  const float peakDeltaMm =
      (fabsf(negativeExcursionMm) > fabsf(positiveExcursionMm))
          ? negativeExcursionMm : positiveExcursionMm;

  const int expectedSign = (requestedChannel == 'R') ? -1 : 1;
  const bool displacementDetected =
      fabsf(signedDeltaMm) >= START_DISPLACEMENT_THRESHOLD_MM;
  const bool directionCorrect =
      displacementDetected && signedDeltaMm * expectedSign > 0.0f;
  const bool successfulStart = displacementDetected && directionCorrect;

  const char *observedDirection = "NO_CLEAR_MOVEMENT";
  if (signedDeltaMm >= START_DISPLACEMENT_THRESHOLD_MM) {
    observedDirection = "DISTANCE_INCREASES";
  } else if (signedDeltaMm <= -START_DISPLACEMENT_THRESHOLD_MM) {
    observedDirection = "DISTANCE_DECREASES";
  }

  const float meanPulseVelocityMmS =
      (pulseVelocityCount > 0)
          ? static_cast<float>(pulseVelocitySumMmS / pulseVelocityCount)
          : 0.0f;

  Serial.print("# RESULT,test_id=");
  Serial.print(testId);
  Serial.print(",repeat=");
  Serial.print(requestedRepeat);
  Serial.print(",channel=");
  Serial.print(channelName(requestedChannel));
  Serial.print(",pwm=");
  Serial.print(requestedPwm);
  Serial.print(",pulse_ms=");
  Serial.print(PULSE_DURATION_MS);
  Serial.print(",pre_mean_mm=");
  Serial.print(preMeanDistanceMm, 3);
  Serial.print(",post_mean_mm=");
  Serial.print(postMeanDistanceMm, 3);
  Serial.print(",signed_delta_mm=");
  Serial.print(signedDeltaMm, 3);
  Serial.print(",peak_delta_mm=");
  Serial.print(peakDeltaMm, 3);
  Serial.print(",mean_pulse_velocity_mm_s=");
  Serial.print(meanPulseVelocityMmS, 3);
  Serial.print(",max_abs_pulse_velocity_mm_s=");
  Serial.print(maximumAbsolutePulseVelocityMmS, 3);
  Serial.print(",observed_direction=");
  Serial.print(observedDirection);
  Serial.print(",direction_correct=");
  Serial.print(directionCorrect ? 1 : 0);
  Serial.print(",successful_start=");
  Serial.println(successfulStart ? 1 : 0);

  if (sweepActive) {
    const uint8_t pwmIndex = (sweepConditionIndex % (PWM_LEVEL_COUNT * 2)) / 2;
    SweepAggregate &aggregate =
        sweepResults[channelIndex(requestedChannel)][pwmIndex];
    aggregate.attempts++;
    if (successfulStart) aggregate.successfulStarts++;
    aggregate.signedDeltaSumMm += signedDeltaMm;
    aggregate.absoluteDeltaSumMm += fabsf(signedDeltaMm);
    aggregate.peakVelocitySumMmS += maximumAbsolutePulseVelocityMmS;
  }

  state = State::COOLDOWN;
  stateStartMs = millis();
  Serial.println("# COOLDOWN");
}

void completeCentring()
{
  disableMotor();
  Serial.print("# CENTRED,distance_mm=");
  Serial.println(latestFilteredDistanceMm, 3);

  if (centrePurpose == CentrePurpose::BEFORE_TEST) {
    beginTestAcquisition();
  } else if (centrePurpose == CentrePurpose::FINAL_SWEEP_RETURN) {
    printSweepSummary();
    returnToIdle();
  } else if (centrePurpose == CentrePurpose::AFTER_SINGLE_TEST) {
    Serial.println("# SINGLE_TEST_COMPLETE,final_position=centred");
    returnToIdle();
  } else {
    Serial.println("# MANUAL_CENTRING_COMPLETE");
    returnToIdle();
  }
}

void processCentringSample()
{
  const float errorMm = CENTRE_MM - filteredDistanceMm;

  if (fabsf(errorMm) <= CENTRE_TOLERANCE_MM) {
    disableMotor();
    centreStableSampleCount++;
    if (centreStableSampleCount >= CENTRE_STABLE_SAMPLES) {
      state = State::CENTRE_SETTLE;
      stateStartMs = millis();
      Serial.print("# CENTRE_TOLERANCE_REACHED,distance_mm=");
      Serial.println(filteredDistanceMm, 3);
    }
    return;
  }

  centreStableSampleCount = 0;
  const float pwmFloat = RETURN_MIN_PWM + RETURN_PWM_PER_MM * fabsf(errorMm);
  uint8_t pwm = static_cast<uint8_t>(roundf(pwmFloat));
  if (pwm < RETURN_MIN_PWM) pwm = RETURN_MIN_PWM;
  if (pwm > RETURN_MAX_PWM) pwm = RETURN_MAX_PWM;

  // Positive error requires increasing sensor distance: LPWM.
  // Negative error requires decreasing sensor distance: RPWM.
  const char channel = (errorMm > 0.0f) ? 'L' : 'R';
  commandMotor(channel, pwm);

  if (millis() - lastCentreReportMs >= 500) {
    Serial.print("# CENTRING,distance_mm=");
    Serial.print(filteredDistanceMm, 3);
    Serial.print(",error_mm=");
    Serial.print(errorMm, 3);
    Serial.print(",channel=");
    Serial.print(channelName(channel));
    Serial.print(",pwm=");
    Serial.println(pwm);
    lastCentreReportMs = millis();
  }
}

void processTestSample(uint32_t nowUs, uint16_t rawDistanceMm,
                       uint8_t rangeStatus)
{
  if (state != State::PRE && state != State::PULSE && state != State::POST) {
    return;
  }

  printCsvRow(nowUs, rawDistanceMm, rangeStatus);

  if (state == State::PRE) {
    preDistanceSumMm += filteredDistanceMm;
    preSampleCount++;

    if (preSampleCount >= PRE_SAMPLES_REQUIRED) {
      preMeanDistanceMm =
          static_cast<float>(preDistanceSumMm / preSampleCount);

      if (fabsf(preMeanDistanceMm - CENTRE_MM)
          > CENTRE_RESTART_TOLERANCE_MM) {
        abortAll("pre_test_position_not_centred");
        return;
      }

      minimumObservedMm = preMeanDistanceMm;
      maximumObservedMm = preMeanDistanceMm;
      commandMotor(requestedChannel, requestedPwm);
      pulseStartMs = millis();
      state = State::PULSE;
      Serial.print("# PULSE_STARTED,test_id=");
      Serial.println(testId);
    }
    return;
  }

  if (filteredDistanceMm < minimumObservedMm) {
    minimumObservedMm = filteredDistanceMm;
  }
  if (filteredDistanceMm > maximumObservedMm) {
    maximumObservedMm = filteredDistanceMm;
  }

  if (state == State::PULSE) {
    pulseVelocitySumMmS += filteredVelocityMmS;
    pulseVelocityCount++;
    const float absoluteVelocity = fabsf(filteredVelocityMmS);
    if (absoluteVelocity > maximumAbsolutePulseVelocityMmS) {
      maximumAbsolutePulseVelocityMmS = absoluteVelocity;
    }
  } else if (state == State::POST) {
    postDistanceSumMm += filteredDistanceMm;
    postSampleCount++;
    if (postSampleCount >= POST_SAMPLES_REQUIRED) finishTest();
  }
}

void processValidSensorSample(uint32_t nowUs, uint16_t rawDistanceMm,
                              uint8_t rangeStatus)
{
  updateFilters(rawDistanceMm, nowUs);
  latestFilteredDistanceMm = filteredDistanceMm;
  latestValidDistanceMs = millis();
  latestDistanceValid = true;

  if (state != State::IDLE
      && (filteredDistanceMm <= SOFT_MIN_MM
          || filteredDistanceMm >= SOFT_MAX_MM)) {
    abortAll("software_limit");
    return;
  }

  if (state == State::CENTRING) {
    processCentringSample();
  } else if (state == State::CENTRE_SETTLE) {
    if (fabsf(filteredDistanceMm - CENTRE_MM)
        > CENTRE_RESTART_TOLERANCE_MM) {
      state = State::CENTRING;
      stateStartMs = millis();
      centreStableSampleCount = 0;
      Serial.println("# CENTRE_SETTLE_LOST,recentring");
    }
  } else {
    processTestSample(nowUs, rawDistanceMm, rangeStatus);
  }
}

void pollSensor()
{
  const uint32_t nowUs = micros();
  if (nowUs - lastSensorPollUs < SENSOR_POLL_INTERVAL_US) return;
  lastSensorPollUs = nowUs;

  uint8_t dataReady = 0;
  const uint8_t checkStatus = tof.VL53L4CD_CheckForDataReady(&dataReady);
  if (checkStatus != 0) {
    registerSensorBusError("check_ready", checkStatus);
    return;
  }
  if (dataReady == 0) {
    consecutiveI2cErrors = 0;
    return;
  }

  VL53L4CD_Result_t result;
  const uint8_t getStatus = tof.VL53L4CD_GetResult(&result);
  const uint8_t clearStatus = tof.VL53L4CD_ClearInterrupt();
  if (getStatus != 0 || clearStatus != 0) {
    registerSensorBusError(
        getStatus != 0 ? "get_result" : "clear_interrupt",
        getStatus != 0 ? getStatus : clearStatus);
    return;
  }
  consecutiveI2cErrors = 0;

  lastSensorDataMs = millis();
  if (result.range_status != 0) {
    latestDistanceValid = false;
    if (state != State::IDLE || motorRunning) {
      abortAll("invalid_range_status");
    }
    return;
  }

  processValidSensorSample(
      micros(), result.distance_mm, result.range_status);
}

void updateTimedStates()
{
  if (state == State::PULSE
      && motorRunning
      && millis() - pulseStartMs >= PULSE_DURATION_MS) {
    disableMotor();
    state = State::POST;
    postSampleCount = 0;
    postDistanceSumMm = 0.0;
    Serial.print("# PULSE_STOPPED,test_id=");
    Serial.println(testId);
  }

  if (state == State::CENTRING
      && millis() - stateStartMs >= CENTRE_TIMEOUT_MS) {
    abortAll("centring_timeout");
    return;
  }

  if (state == State::CENTRE_SETTLE
      && millis() - stateStartMs >= CENTRE_SETTLE_MS) {
    completeCentring();
    return;
  }

  if (state == State::COOLDOWN
      && millis() - stateStartMs >= COOLDOWN_MS) {
    if (sweepActive) {
      sweepConditionIndex++;
      if (sweepConditionIndex >= TOTAL_SWEEP_TESTS) {
        beginCentring(CentrePurpose::FINAL_SWEEP_RETURN);
      } else {
        loadSweepCondition(sweepConditionIndex);
        beginCentring(CentrePurpose::BEFORE_TEST);
      }
    } else if (singleTestActive) {
      beginCentring(CentrePurpose::AFTER_SINGLE_TEST);
    } else {
      returnToIdle();
    }
  }
}

void printStatus()
{
  Serial.print("# STATUS,state=");
  Serial.print(stateName(state));
  Serial.print(",distance_valid=");
  Serial.print(latestDistanceValid ? 1 : 0);
  if (latestDistanceValid) {
    Serial.print(",filtered_mm=");
    Serial.print(latestFilteredDistanceMm, 3);
    Serial.print(",centre_error_mm=");
    Serial.print(CENTRE_MM - latestFilteredDistanceMm, 3);
  }
  Serial.print(",motor_channel=");
  Serial.print(activeMotorChannel);
  Serial.print(",motor_pwm=");
  Serial.println(activeMotorPwm);
}

void printHelp()
{
  Serial.println("# COMMANDS");
  Serial.println("# C       = automatic return to 67.01 mm centre only");
  Serial.println("# T R 80  = one RPWM test at PWM 80, with automatic return");
  Serial.println("# T L 80  = one LPWM test at PWM 80, with automatic return");
  Serial.println("# A       = official 36-test automatic characterisation sweep");
  Serial.println("# D       = print current sensor and motor status");
  Serial.println("# X       = immediate motor stop and abort");
  Serial.println("# H       = print this help");
}

void processCommand(String command)
{
  command.trim();
  command.toUpperCase();
  if (command.length() == 0) return;

  const char action = command.charAt(0);
  if (action == 'X') {
    abortAll("manual_emergency_stop");
    return;
  }
  if (action == 'D') {
    printStatus();
    return;
  }
  if (action == 'H') {
    printHelp();
    return;
  }
  if (state != State::IDLE) {
    Serial.println("# COMMAND_REJECTED,reason=system_busy,use_X_to_abort");
    return;
  }

  if (action == 'C') {
    sweepActive = false;
    singleTestActive = false;
    beginCentring(CentrePurpose::MANUAL_ONLY);
  } else if (action == 'A') {
    startAutomaticSweep();
  } else if (action == 'T') {
    char channel = '-';
    int pwm = 0;
    if (sscanf(command.c_str(), "T %c %d", &channel, &pwm) != 2
        || (channel != 'R' && channel != 'L')
        || !validRequestedPwm(pwm)) {
      Serial.println("# COMMAND_ERROR,use=T_R_80_or_T_L_80,pwm_range=50-90");
      return;
    }
    startSingleTest(channel, static_cast<uint8_t>(pwm));
  } else {
    Serial.println("# UNKNOWN_COMMAND,send_H_for_help");
  }
}

void readSerialCommands()
{
  while (Serial.available() > 0) {
    const char character = static_cast<char>(Serial.read());
    if (character == '\n' || character == '\r') {
      if (serialLine.length() > 0) {
        processCommand(serialLine);
        serialLine = "";
      }
    } else if (serialLine.length() < 48) {
      serialLine += character;
    }
  }
}

void fatalError(const char *message, uint8_t code)
{
  disableMotor();
  Serial.print("# FATAL_ERROR,message=");
  Serial.print(message);
  Serial.print(",code=");
  Serial.println(code);
  while (true) {
    disableMotor();
    delay(1000);
  }
}

void setup()
{
  Serial.begin(115200);
  delay(750);

  pinMode(R_EN_PIN, OUTPUT);
  pinMode(L_EN_PIN, OUTPUT);
  digitalWrite(R_EN_PIN, LOW);
  digitalWrite(L_EN_PIN, LOW);

  const bool rpwmAttached =
      ledcAttach(RPWM_PIN, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  const bool lpwmAttached =
      ledcAttach(LPWM_PIN, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  if (!rpwmAttached || !lpwmAttached) {
    Serial.println("# FATAL_ERROR,PWM_initialisation_failed");
    while (true) {
      disableMotor();
      delay(1000);
    }
  }
  disableMotor();

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  tof.begin();

  uint8_t status = tof.InitSensor();
  if (status != 0) fatalError("sensor_initialisation_failed", status);

  status = tof.VL53L4CD_SetRangeTiming(
      TIMING_BUDGET_MS, INTER_MEASUREMENT_MS);
  if (status != 0) fatalError("set_range_timing_failed", status);

  status = tof.VL53L4CD_StartRanging();
  if (status != 0) fatalError("start_ranging_failed", status);

  lastSensorDataMs = millis();

  Serial.println("# Section 6.4 motor-driver command characterisation");
  Serial.println("# RPWM decreases distance; LPWM increases distance.");
  Serial.println("# Software limits=42-93_mm,centre=67.01_mm,pulse=150_ms");
  Serial.println("# Sensor_poll=2_ms,abort_after=3_consecutive_I2C_errors");
  Serial.println("# No mechanical limit switches: keep physical power switch accessible.");
  printHelp();
  Serial.println("# SENSOR_WARMUP,wait_then_send_D");
}

void loop()
{
  // Read X before any other work so an emergency stop is serviced first.
  readSerialCommands();
  updateTimedStates();
  pollSensor();
  updateTimedStates();

  if ((state != State::IDLE || motorRunning)
      && millis() - lastSensorDataMs >= SENSOR_TIMEOUT_MS) {
    abortAll("sensor_timeout");
  }

  delayMicroseconds(250);
}
