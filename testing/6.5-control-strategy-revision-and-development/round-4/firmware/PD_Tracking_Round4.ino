#include <Arduino.h>
#include <Wire.h>
#include <vl53l4cd_class.h>
#include <math.h>

// ============================================================
// Section 6.5 - Closed-loop control strategy development
// ESP32-WROOM-32E + VL53L4CD + BTS7960 + JGA25-370
//
// The controller tracks either a constant displacement reference or a
// sinusoidal reference. It is an experimental PWM-domain PD controller,
// not a calibrated force controller.
// ============================================================

// VL53L4CD wiring.
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int XSHUT_PIN = -1;

// BTS7960 wiring.
constexpr uint8_t RPWM_PIN = 25;
constexpr uint8_t LPWM_PIN = 26;
constexpr uint8_t R_EN_PIN = 27;
constexpr uint8_t L_EN_PIN = 14;

constexpr uint32_t PWM_FREQUENCY_HZ = 20000;
constexpr uint8_t PWM_RESOLUTION_BITS = 8;

// Sensor configuration: nominal 50 Hz.
constexpr uint32_t TIMING_BUDGET_MS = 20;
constexpr uint32_t INTER_MEASUREMENT_MS = 0;
constexpr uint32_t SENSOR_POLL_INTERVAL_US = 2000;
constexpr uint32_t SENSOR_TIMEOUT_MS = 200;
constexpr uint8_t MAX_CONSECUTIVE_I2C_ERRORS = 3;

// Measured geometry from Section 6.3.
constexpr float CENTRE_MM = 67.01f;
constexpr float SOFT_MIN_MM = 42.0f;
constexpr float SOFT_MAX_MM = 93.0f;
constexpr float MAX_REFERENCE_DISPLACEMENT_MM = 10.0f;

// Motor command limits from Section 6.4.
constexpr uint32_t DIRECTION_CHANGE_DEADTIME_MS = 20;
constexpr uint32_t MIN_DIRECTION_REVERSAL_INTERVAL_MS = 120;

// Tuning round 4: hybrid time-proportioned motor bursts. Tracking uses a
// shorter observation interval to improve visible continuity, while automatic
// centring retains the proven round-3 observation interval for stability.
constexpr uint8_t TRACKING_BURST_PWM = 75;
constexpr uint32_t TRACKING_BURST_MIN_MS = 50;
constexpr uint32_t TRACKING_BURST_MAX_MS = 70;
constexpr float TRACKING_BURST_MS_PER_EFFORT = 4.0f;
constexpr uint32_t TRACKING_OBSERVATION_MS = 40;
constexpr uint8_t CENTRING_BURST_PWM = 80;
constexpr uint32_t CENTRING_BURST_MS = 60;
constexpr uint32_t CENTRING_OBSERVATION_MS = 120;

// Initial experimental PD gains in PWM-domain units.
// u = KP*position_error + KD*velocity_error
constexpr float KP_PWM_PER_MM = 2.0f;
constexpr float KD_PWM_PER_MM_S = 0.04f;
constexpr float POSITION_ERROR_DEADBAND_MM = 0.60f;
constexpr float VELOCITY_ERROR_DEADBAND_MM_S = 4.0f;
constexpr float EFFORT_ON_THRESHOLD_PWM = 3.0f;
constexpr float EFFORT_OFF_THRESHOLD_PWM = 1.0f;

// Signal conditioning.
constexpr float POSITION_FILTER_ALPHA = 0.70f;
constexpr float VELOCITY_FILTER_ALPHA = 0.90f;

// Automatic centring before and after each closed-loop test.
constexpr float CENTRE_TOLERANCE_MM = 2.0f;
constexpr float CENTRE_RESTART_TOLERANCE_MM = 3.0f;
constexpr uint8_t CENTRE_STABLE_SAMPLES = 3;
constexpr uint32_t CENTRE_TIMEOUT_MS = 10000;
constexpr uint32_t CENTRE_SETTLE_MS = 300;

constexpr float TWO_PI_F = 6.28318530718f;

VL53L4CD tof(&Wire, XSHUT_PIN);

enum class State : uint8_t {
  IDLE,
  CENTRING,
  CENTRE_SETTLE,
  STEP_TRACKING,
  SINE_TRACKING
};

enum class PendingRun : uint8_t {
  NONE,
  CENTRE_ONLY,
  STEP,
  SINE,
  RETURN_AFTER_RUN
};

State state = State::IDLE;
PendingRun pendingRun = PendingRun::NONE;

bool motorRunning = false;
char activeMotorChannel = '-';
uint8_t activeMotorPwm = 0;
char previousRequestedChannel = '-';
uint32_t directionDeadtimeUntilMs = 0;
bool motorBurstActive = false;
uint32_t motorBurstEndMs = 0;
uint32_t motorObservationUntilMs = 0;
uint32_t activeBurstObservationMs = 0;

uint32_t stateStartMs = 0;
uint32_t lastSensorPollUs = 0;
uint32_t lastSensorDataMs = 0;
uint32_t latestValidDistanceMs = 0;
uint32_t lastCentreReportMs = 0;
uint8_t centreStableSampleCount = 0;

uint32_t totalI2cWarnings = 0;
uint8_t consecutiveI2cErrors = 0;

bool latestDistanceValid = false;
float latestFilteredDistanceMm = 0.0f;

uint16_t medianWindow[3] = {0, 0, 0};
uint8_t medianCount = 0;
uint8_t medianWriteIndex = 0;
bool positionFilterInitialised = false;
bool velocityFilterInitialised = false;
float filteredDistanceMm = 0.0f;
float previousFilteredDistanceMm = 0.0f;
float filteredVelocityMmS = 0.0f;
uint32_t lastValidPositionUs = 0;

float requestedStepMm = 0.0f;
float requestedAmplitudeMm = 8.0f;
float requestedFrequencyHz = 0.20f;
uint32_t requestedDurationMs = 20000;

uint32_t runId = 0;
uint32_t runStartUs = 0;
uint32_t runSampleNumber = 0;
uint32_t runI2cWarningsAtStart = 0;
double squaredErrorSum = 0.0;
double absoluteErrorSum = 0.0;
float maximumAbsoluteErrorMm = 0.0f;
float minimumMeasuredDisplacementMm = 0.0f;
float maximumMeasuredDisplacementMm = 0.0f;
uint32_t saturatedSampleCount = 0;
uint32_t directionSwitchCount = 0;
uint32_t motorBurstCount = 0;
char lastAppliedControlChannel = '-';
char controlHysteresisState = '-';
uint32_t lastAppliedDirectionChangeMs = 0;

String serialLine;

const char *stateName(State value)
{
  switch (value) {
    case State::CENTRING: return "CENTRING";
    case State::CENTRE_SETTLE: return "CENTRE_SETTLE";
    case State::STEP_TRACKING: return "STEP";
    case State::SINE_TRACKING: return "SINE";
    default: return "IDLE";
  }
}

bool trackingActive()
{
  return state == State::STEP_TRACKING || state == State::SINE_TRACKING;
}

void writeMotorOutputs(char channel, uint8_t pwm)
{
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

void disableMotor(bool clearDirectionHistory = true)
{
  ledcWrite(RPWM_PIN, 0);
  ledcWrite(LPWM_PIN, 0);
  digitalWrite(R_EN_PIN, LOW);
  digitalWrite(L_EN_PIN, LOW);
  motorRunning = false;
  activeMotorChannel = '-';
  activeMotorPwm = 0;
  if (clearDirectionHistory) {
    previousRequestedChannel = '-';
    directionDeadtimeUntilMs = 0;
  }
}

bool requestMotor(char channel, uint8_t pwm)
{
  if ((channel != 'R' && channel != 'L') || pwm == 0) {
    disableMotor(false);
    return false;
  }

  const uint32_t nowMs = millis();
  if (previousRequestedChannel != '-'
      && channel != previousRequestedChannel) {
    disableMotor(false);
    previousRequestedChannel = channel;
    directionDeadtimeUntilMs = nowMs + DIRECTION_CHANGE_DEADTIME_MS;
    return false;
  }

  previousRequestedChannel = channel;
  if (nowMs < directionDeadtimeUntilMs) {
    disableMotor(false);
    return false;
  }

  writeMotorOutputs(channel, pwm);
  return true;
}

void cancelMotorBurst(bool clearDirectionHistory = true)
{
  motorBurstActive = false;
  motorBurstEndMs = 0;
  motorObservationUntilMs = 0;
  activeBurstObservationMs = 0;
  disableMotor(clearDirectionHistory);
}

bool motorBurstReady()
{
  return !motorBurstActive && millis() >= motorObservationUntilMs;
}

bool startMotorBurst(
    char channel,
    uint8_t pwm,
    uint32_t durationMs,
    uint32_t observationMs)
{
  if (!motorBurstReady()) return false;
  if (!requestMotor(channel, pwm)) return false;

  motorBurstActive = true;
  motorBurstEndMs = millis() + durationMs;
  activeBurstObservationMs = observationMs;
  return true;
}

void updateMotorBurstTiming()
{
  if (motorBurstActive && millis() >= motorBurstEndMs) {
    disableMotor(false);
    motorBurstActive = false;
    motorBurstEndMs = 0;
    motorObservationUntilMs = millis() + activeBurstObservationMs;
    activeBurstObservationMs = 0;
  }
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
    previousFilteredDistanceMm = medianDistanceMm;
    positionFilterInitialised = true;
  } else {
    previousFilteredDistanceMm = filteredDistanceMm;
    filteredDistanceMm =
        POSITION_FILTER_ALPHA * filteredDistanceMm
        + (1.0f - POSITION_FILTER_ALPHA) * medianDistanceMm;
  }

  float rawVelocityMmS = 0.0f;
  if (lastValidPositionUs != 0) {
    const float dtS = (nowUs - lastValidPositionUs) * 1.0e-6f;
    if (dtS > 0.0f) {
      rawVelocityMmS =
          (filteredDistanceMm - previousFilteredDistanceMm) / dtS;
    }
  }
  lastValidPositionUs = nowUs;

  if (!velocityFilterInitialised) {
    filteredVelocityMmS = rawVelocityMmS;
    velocityFilterInitialised = true;
  } else {
    filteredVelocityMmS =
        VELOCITY_FILTER_ALPHA * filteredVelocityMmS
        + (1.0f - VELOCITY_FILTER_ALPHA) * rawVelocityMmS;
  }
}

void returnToIdle()
{
  cancelMotorBurst();
  state = State::IDLE;
  pendingRun = PendingRun::NONE;
}

void abortAll(const char *reason)
{
  cancelMotorBurst();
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

void beginCentring(PendingRun nextAction)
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

  cancelMotorBurst();
  pendingRun = nextAction;
  centreStableSampleCount = 0;
  state = State::CENTRING;
  stateStartMs = millis();
  lastCentreReportMs = 0;

  Serial.print("# CENTRING_STARTED,target_mm=");
  Serial.print(CENTRE_MM, 2);
  Serial.print(",current_mm=");
  Serial.println(latestFilteredDistanceMm, 3);
}

void processCentringSample()
{
  const float errorMm = CENTRE_MM - filteredDistanceMm;
  if (fabsf(errorMm) <= CENTRE_TOLERANCE_MM) {
    cancelMotorBurst(false);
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
  const char channel = errorMm > 0.0f ? 'L' : 'R';
  startMotorBurst(
      channel,
      CENTRING_BURST_PWM,
      CENTRING_BURST_MS,
      CENTRING_OBSERVATION_MS);

  if (millis() - lastCentreReportMs >= 250) {
    lastCentreReportMs = millis();
    Serial.print("# CENTRING,distance_mm=");
    Serial.print(filteredDistanceMm, 3);
    Serial.print(",error_mm=");
    Serial.print(errorMm, 3);
    Serial.print(",channel=");
    Serial.print(channel == 'L' ? "LPWM" : "RPWM");
    Serial.print(",pwm=");
    Serial.print(motorRunning ? activeMotorPwm : 0);
    Serial.print(",burst_phase=");
    Serial.println(motorBurstActive
                       ? "ON"
                       : (millis() < motorObservationUntilMs
                              ? "OBSERVE" : "READY"));
  }
}

void resetRunStatistics()
{
  runSampleNumber = 0;
  squaredErrorSum = 0.0;
  absoluteErrorSum = 0.0;
  maximumAbsoluteErrorMm = 0.0f;
  minimumMeasuredDisplacementMm = 1000000.0f;
  maximumMeasuredDisplacementMm = -1000000.0f;
  saturatedSampleCount = 0;
  directionSwitchCount = 0;
  motorBurstCount = 0;
  lastAppliedControlChannel = '-';
  controlHysteresisState = '-';
  lastAppliedDirectionChangeMs = 0;
  runI2cWarningsAtStart = totalI2cWarnings;
}

void printCsvHeader()
{
  Serial.println(
      "run_id,mode,sample,time_ms,time_s,reference_displacement_mm,"
      "measured_displacement_mm,distance_mm,error_mm,"
      "reference_velocity_mm_s,measured_velocity_mm_s,p_term,d_term,"
      "control_effort,pwm,channel,burst_phase,motor_burst_count,"
      "saturated,range_status");
}

void startTrackingRun(State requestedState)
{
  cancelMotorBurst();
  resetRunStatistics();
  runId++;
  runStartUs = micros();
  state = requestedState;

  Serial.print("# RUN_STARTED,run_id=");
  Serial.print(runId);
  Serial.print(",mode=");
  Serial.print(stateName(state));
  if (state == State::STEP_TRACKING) {
    Serial.print(",reference_mm=");
    Serial.print(requestedStepMm, 3);
  } else {
    Serial.print(",amplitude_mm=");
    Serial.print(requestedAmplitudeMm, 3);
    Serial.print(",frequency_hz=");
    Serial.print(requestedFrequencyHz, 3);
  }
  Serial.print(",duration_s=");
  Serial.print(requestedDurationMs / 1000.0f, 2);
  Serial.print(",kp=");
  Serial.print(KP_PWM_PER_MM, 3);
  Serial.print(",kd=");
  Serial.println(KD_PWM_PER_MM_S, 3);
  printCsvHeader();
}

void finishTrackingRun()
{
  cancelMotorBurst();
  const double sampleCount = runSampleNumber;
  const double rmseMm = sampleCount > 0.0
      ? sqrt(squaredErrorSum / sampleCount) : 0.0;
  const double maeMm = sampleCount > 0.0
      ? absoluteErrorSum / sampleCount : 0.0;
  const double saturationPercent = sampleCount > 0.0
      ? 100.0 * saturatedSampleCount / sampleCount : 0.0;
  const float peakToPeakMm = runSampleNumber > 0
      ? maximumMeasuredDisplacementMm - minimumMeasuredDisplacementMm : 0.0f;

  Serial.print("# RUN_SUMMARY,run_id=");
  Serial.print(runId);
  Serial.print(",mode=");
  Serial.print(stateName(state));
  Serial.print(",samples=");
  Serial.print(runSampleNumber);
  Serial.print(",rmse_mm=");
  Serial.print(rmseMm, 3);
  Serial.print(",mae_mm=");
  Serial.print(maeMm, 3);
  Serial.print(",max_abs_error_mm=");
  Serial.print(maximumAbsoluteErrorMm, 3);
  Serial.print(",measured_min_mm=");
  Serial.print(minimumMeasuredDisplacementMm, 3);
  Serial.print(",measured_max_mm=");
  Serial.print(maximumMeasuredDisplacementMm, 3);
  Serial.print(",measured_pkpk_mm=");
  Serial.print(peakToPeakMm, 3);
  Serial.print(",saturation_percent=");
  Serial.print(saturationPercent, 1);
  Serial.print(",direction_switches=");
  Serial.print(directionSwitchCount);
  Serial.print(",motor_bursts=");
  Serial.print(motorBurstCount);
  Serial.print(",i2c_warnings=");
  Serial.println(totalI2cWarnings - runI2cWarningsAtStart);
  Serial.println("# RUN_COMPLETE,automatic_return_to_centre");

  beginCentring(PendingRun::RETURN_AFTER_RUN);
}

void calculateReference(
    float elapsedS, float &referenceMm, float &referenceVelocityMmS)
{
  if (state == State::STEP_TRACKING) {
    referenceMm = requestedStepMm;
    referenceVelocityMmS = 0.0f;
  } else {
    const float omega = TWO_PI_F * requestedFrequencyHz;
    referenceMm = requestedAmplitudeMm * sinf(omega * elapsedS);
    referenceVelocityMmS =
        requestedAmplitudeMm * omega * cosf(omega * elapsedS);
  }
}

char selectControlChannel(float controlEffort, bool insideStopBand)
{
  char proposedChannel = controlHysteresisState;

  if (insideStopBand) {
    proposedChannel = '-';
  } else if (controlHysteresisState == 'L') {
    if (controlEffort <= -EFFORT_ON_THRESHOLD_PWM) {
      proposedChannel = 'R';
    } else if (controlEffort <= EFFORT_OFF_THRESHOLD_PWM) {
      proposedChannel = '-';
    }
  } else if (controlHysteresisState == 'R') {
    if (controlEffort >= EFFORT_ON_THRESHOLD_PWM) {
      proposedChannel = 'L';
    } else if (controlEffort >= -EFFORT_OFF_THRESHOLD_PWM) {
      proposedChannel = '-';
    }
  } else {
    if (controlEffort >= EFFORT_ON_THRESHOLD_PWM) {
      proposedChannel = 'L';
    } else if (controlEffort <= -EFFORT_ON_THRESHOLD_PWM) {
      proposedChannel = 'R';
    }
  }

  // A direction reversal is accepted only after the previous direction has
  // existed for at least 120 ms. During the blocked interval the motor is off.
  if (proposedChannel != '-'
      && lastAppliedControlChannel != '-'
      && proposedChannel != lastAppliedControlChannel
      && millis() - lastAppliedDirectionChangeMs
             < MIN_DIRECTION_REVERSAL_INTERVAL_MS) {
    proposedChannel = '-';
  }

  controlHysteresisState = proposedChannel;
  return proposedChannel;
}

void processTrackingSample(uint32_t nowUs, uint8_t rangeStatus)
{
  const uint32_t elapsedUs = nowUs - runStartUs;
  if (elapsedUs >= requestedDurationMs * 1000UL) {
    finishTrackingRun();
    return;
  }

  const float elapsedS = elapsedUs * 1.0e-6f;
  float referenceMm = 0.0f;
  float referenceVelocityMmS = 0.0f;
  calculateReference(elapsedS, referenceMm, referenceVelocityMmS);

  const float measuredMm = filteredDistanceMm - CENTRE_MM;
  const float positionErrorMm = referenceMm - measuredMm;
  const float velocityErrorMmS =
      referenceVelocityMmS - filteredVelocityMmS;
  const float pTerm = KP_PWM_PER_MM * positionErrorMm;
  const float dTerm = KD_PWM_PER_MM_S * velocityErrorMmS;
  const float controlEffort = pTerm + dTerm;

  bool saturated = false;
  uint8_t appliedPwm = 0;
  char requestedChannel = '-';

  const bool insideStopBand =
      fabsf(positionErrorMm) <= POSITION_ERROR_DEADBAND_MM
      && fabsf(velocityErrorMmS) <= VELOCITY_ERROR_DEADBAND_MM_S;

  if (motorBurstActive
      && ((activeMotorChannel == 'R'
           && filteredDistanceMm <= SOFT_MIN_MM + 1.0f)
          || (activeMotorChannel == 'L'
              && filteredDistanceMm >= SOFT_MAX_MM - 1.0f))) {
    abortAll("active_burst_towards_software_limit");
    return;
  }

  if (motorBurstActive) {
    requestedChannel = activeMotorChannel;
    appliedPwm = activeMotorPwm;
  } else if (millis() < motorObservationUntilMs) {
    requestedChannel = '-';
    appliedPwm = 0;
  } else {
    requestedChannel = selectControlChannel(controlEffort, insideStopBand);

    if (requestedChannel != '-') {
      // Never drive farther outside the software limits.
      if ((requestedChannel == 'R'
           && filteredDistanceMm <= SOFT_MIN_MM + 1.0f)
          || (requestedChannel == 'L'
              && filteredDistanceMm >= SOFT_MAX_MM - 1.0f)) {
        abortAll("command_towards_software_limit");
        return;
      }

      const float effortAboveThreshold =
          fmaxf(0.0f, fabsf(controlEffort) - EFFORT_ON_THRESHOLD_PWM);
      const uint32_t burstDurationMs = static_cast<uint32_t>(constrain(
          static_cast<int>(lroundf(
              TRACKING_BURST_MIN_MS
              + TRACKING_BURST_MS_PER_EFFORT * effortAboveThreshold)),
          static_cast<int>(TRACKING_BURST_MIN_MS),
          static_cast<int>(TRACKING_BURST_MAX_MS)));

      if (startMotorBurst(
              requestedChannel,
              TRACKING_BURST_PWM,
              burstDurationMs,
              TRACKING_OBSERVATION_MS)) {
        appliedPwm = TRACKING_BURST_PWM;
        motorBurstCount++;
      }
    }
  }

  if (appliedPwm > 0 && requestedChannel != lastAppliedControlChannel) {
    if (lastAppliedControlChannel != '-') directionSwitchCount++;
    lastAppliedControlChannel = requestedChannel;
    lastAppliedDirectionChangeMs = millis();
  }

  runSampleNumber++;
  squaredErrorSum += positionErrorMm * positionErrorMm;
  absoluteErrorSum += fabsf(positionErrorMm);
  maximumAbsoluteErrorMm =
      fmaxf(maximumAbsoluteErrorMm, fabsf(positionErrorMm));
  minimumMeasuredDisplacementMm =
      fminf(minimumMeasuredDisplacementMm, measuredMm);
  maximumMeasuredDisplacementMm =
      fmaxf(maximumMeasuredDisplacementMm, measuredMm);
  if (saturated) saturatedSampleCount++;

  Serial.print(runId);
  Serial.print(',');
  Serial.print(stateName(state));
  Serial.print(',');
  Serial.print(runSampleNumber);
  Serial.print(',');
  Serial.print(elapsedUs / 1000UL);
  Serial.print(',');
  Serial.print(elapsedS, 4);
  Serial.print(',');
  Serial.print(referenceMm, 3);
  Serial.print(',');
  Serial.print(measuredMm, 3);
  Serial.print(',');
  Serial.print(filteredDistanceMm, 3);
  Serial.print(',');
  Serial.print(positionErrorMm, 3);
  Serial.print(',');
  Serial.print(referenceVelocityMmS, 3);
  Serial.print(',');
  Serial.print(filteredVelocityMmS, 3);
  Serial.print(',');
  Serial.print(pTerm, 3);
  Serial.print(',');
  Serial.print(dTerm, 3);
  Serial.print(',');
  Serial.print(controlEffort, 3);
  Serial.print(',');
  Serial.print(appliedPwm);
  Serial.print(',');
  Serial.print(appliedPwm > 0
                   ? (requestedChannel == 'L' ? "LPWM" : "RPWM")
                   : "OFF");
  Serial.print(',');
  Serial.print(motorBurstActive
                   ? "ON"
                   : (millis() < motorObservationUntilMs
                          ? "OBSERVE" : "READY"));
  Serial.print(',');
  Serial.print(motorBurstCount);
  Serial.print(',');
  Serial.print(saturated ? 1 : 0);
  Serial.print(',');
  Serial.println(rangeStatus);
}

void completeCentring()
{
  cancelMotorBurst();
  Serial.print("# CENTRED,distance_mm=");
  Serial.println(filteredDistanceMm, 3);

  const PendingRun action = pendingRun;
  pendingRun = PendingRun::NONE;
  if (action == PendingRun::STEP) {
    startTrackingRun(State::STEP_TRACKING);
  } else if (action == PendingRun::SINE) {
    startTrackingRun(State::SINE_TRACKING);
  } else {
    state = State::IDLE;
    if (action == PendingRun::RETURN_AFTER_RUN) {
      Serial.println("# RETURN_COMPLETE,system_idle");
    } else {
      Serial.println("# MANUAL_CENTRING_COMPLETE");
    }
  }
}

void processValidSensorSample(
    uint32_t nowUs, uint16_t rawDistanceMm, uint8_t rangeStatus)
{
  updateFilters(rawDistanceMm, nowUs);
  latestFilteredDistanceMm = filteredDistanceMm;
  latestValidDistanceMs = millis();
  latestDistanceValid = true;

  if (filteredDistanceMm <= SOFT_MIN_MM
      || filteredDistanceMm >= SOFT_MAX_MM) {
    if (state != State::IDLE || motorRunning) {
      abortAll("software_limit");
    }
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
  } else if (trackingActive()) {
    processTrackingSample(nowUs, rangeStatus);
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

  processValidSensorSample(micros(), result.distance_mm, result.range_status);
}

void updateTimedStates()
{
  updateMotorBurstTiming();

  if (state == State::CENTRING
      && millis() - stateStartMs >= CENTRE_TIMEOUT_MS) {
    abortAll("centring_timeout");
    return;
  }

  if (state == State::CENTRE_SETTLE
      && millis() - stateStartMs >= CENTRE_SETTLE_MS) {
    completeCentring();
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
    Serial.print(",displacement_mm=");
    Serial.print(latestFilteredDistanceMm - CENTRE_MM, 3);
    Serial.print(",velocity_mm_s=");
    Serial.print(filteredVelocityMmS, 3);
  }
  Serial.print(",motor_channel=");
  Serial.print(activeMotorChannel);
  Serial.print(",motor_pwm=");
  Serial.print(activeMotorPwm);
  Serial.print(",burst_phase=");
  Serial.print(motorBurstActive
                   ? "ON"
                   : (millis() < motorObservationUntilMs
                          ? "OBSERVE" : "READY"));
  Serial.print(",i2c_warnings=");
  Serial.println(totalI2cWarnings);
}

void printHelp()
{
  Serial.println("# COMMANDS");
  Serial.println("# C          = automatic return to 67.01 mm centre");
  Serial.println("# P 5 8      = track +5 mm step for 8 s");
  Serial.println("# P -5 8     = track -5 mm step for 8 s");
  Serial.println("# T 8 0.20 20= track 8 mm, 0.20 Hz sine for 20 s");
  Serial.println("# D          = print sensor/controller status");
  Serial.println("# X          = immediate motor stop and abort");
  Serial.println("# H          = print this help");
}

bool readyForNewCommand()
{
  if (state != State::IDLE) {
    Serial.println("# COMMAND_REJECTED,reason=system_busy,use_X_to_abort");
    return false;
  }
  if (!latestDistanceValid
      || millis() - latestValidDistanceMs > SENSOR_TIMEOUT_MS) {
    Serial.println("# COMMAND_REJECTED,reason=no_recent_valid_distance");
    return false;
  }
  return true;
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
  if (!readyForNewCommand()) return;

  if (action == 'C') {
    beginCentring(PendingRun::CENTRE_ONLY);
    return;
  }

  if (action == 'P') {
    float stepMm = 0.0f;
    unsigned long durationS = 0;
    if (sscanf(command.c_str(), "P %f %lu", &stepMm, &durationS) != 2
        || fabsf(stepMm) < 2.0f
        || fabsf(stepMm) > MAX_REFERENCE_DISPLACEMENT_MM
        || durationS < 5 || durationS > 60) {
      Serial.println(
          "# COMMAND_ERROR,use=P_5_8,step=+/-2_to_10_mm,duration=5_to_60_s");
      return;
    }
    requestedStepMm = stepMm;
    requestedDurationMs = static_cast<uint32_t>(durationS * 1000UL);
    beginCentring(PendingRun::STEP);
    return;
  }

  if (action == 'T') {
    float amplitudeMm = 0.0f;
    float frequencyHz = 0.0f;
    unsigned long durationS = 0;
    if (sscanf(
            command.c_str(), "T %f %f %lu",
            &amplitudeMm, &frequencyHz, &durationS) != 3
        || amplitudeMm < 3.0f
        || amplitudeMm > MAX_REFERENCE_DISPLACEMENT_MM
        || frequencyHz < 0.10f || frequencyHz > 0.60f
        || durationS < 10 || durationS > 60) {
      Serial.println(
          "# COMMAND_ERROR,use=T_8_0.20_20,A=3_to_10_mm,f=0.10_to_0.60_Hz,duration=10_to_60_s");
      return;
    }
    requestedAmplitudeMm = amplitudeMm;
    requestedFrequencyHz = frequencyHz;
    requestedDurationMs = static_cast<uint32_t>(durationS * 1000UL);
    beginCentring(PendingRun::SINE);
    return;
  }

  Serial.println("# UNKNOWN_COMMAND,send_H_for_help");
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
    } else if (serialLine.length() < 64) {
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

  Serial.println("# Section 6.5 PD closed-loop trajectory tracking - tuning round 4");
  Serial.println("# x=distance-67.01_mm; positive_u=LPWM; negative_u=RPWM");
  Serial.println("# Tracking_burst=PWM75,duration=50-70_ms,observe=40_ms");
  Serial.println("# Centring_burst=PWM80,duration=60_ms,observe=120_ms,tolerance=+/-2_mm");
  Serial.println("# Software_limits=42-93_mm");
  Serial.println("# Gains:Kp=2.0_PWM/mm,Kd=0.04_PWM/(mm/s)");
  Serial.println("# Filters:position_alpha=0.70,velocity_alpha=0.90");
  Serial.println("# Output_hysteresis:on=3.0,off=1.0,min_reversal_interval=120_ms");
  Serial.println("# Sensor_poll=2_ms,abort_after=3_consecutive_I2C_errors");
  Serial.println("# Keep the physical 12 V power switch accessible.");
  printHelp();
  Serial.println("# SENSOR_WARMUP,wait_then_send_D");
}

void loop()
{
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
