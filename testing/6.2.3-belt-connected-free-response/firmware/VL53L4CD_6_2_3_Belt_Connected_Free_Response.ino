#include <Arduino.h>
#include <Wire.h>
#include <vl53l4cd_class.h>
#include <math.h>

// ============================================================
// Section 6.2.3: belt-connected, motor-unpowered free response
//
// REQUIRED PHYSICAL CONFIGURATION:
//   1. Timing belt fully connected and tensioned as in the control setup.
//   2. Belt motion back-drives the JGA25-370 motor and gearbox.
//   3. BTS7960 12 V motor supply switched OFF.
//   4. RPWM, LPWM, R_EN and L_EN remain LOW in every software state.
//
// This test quantifies how belt, motor and gearbox back-drive resistance
// change the passive release response. The motor is never actively driven.
// ============================================================

constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int XSHUT_PIN = -1;

constexpr uint8_t RPWM_PIN = 25;
constexpr uint8_t LPWM_PIN = 26;
constexpr uint8_t R_EN_PIN = 27;
constexpr uint8_t L_EN_PIN = 14;

constexpr uint32_t TIMING_BUDGET_MS = 20;
constexpr uint32_t INTER_MEASUREMENT_MS = 0;
constexpr uint32_t SENSOR_TIMEOUT_MS = 500;

constexpr uint32_t BASELINE_DURATION_MS = 3000;
constexpr uint32_t BASELINE_WARMUP_MS = 500;
constexpr uint32_t COUNTDOWN_DURATION_MS = 3000;
constexpr uint32_t RECORD_DURATION_MS = 10000;
constexpr uint32_t GUIDE_INTERVAL_MS = 500;

constexpr float EMPIRICAL_CENTRE_MM = 68.457f;
constexpr float CENTRE_START_TOLERANCE_MM = 3.5f;
constexpr float DEFAULT_OFFSET_MM = 15.0f;
constexpr float MIN_OFFSET_MAGNITUDE_MM = 5.0f;
constexpr float MAX_OFFSET_MAGNITUDE_MM = 15.0f;
constexpr float READY_POSITION_TOLERANCE_MM = 2.0f;
constexpr float READY_VELOCITY_LIMIT_MM_S = 40.0f;
constexpr uint8_t READY_STABLE_SAMPLES = 5;

// Software limits cannot physically stop passive cart motion. Keep the cart
// well inside the travel and be ready to catch it manually if necessary.
constexpr float ABSOLUTE_MIN_MM = 42.0f;
constexpr float ABSOLUTE_MAX_MM = 93.0f;

constexpr float MOTION_POSITION_CHANGE_MM = 1.5f;
constexpr float MOTION_VELOCITY_THRESHOLD_MM_S = 20.0f;

constexpr float POSITION_FILTER_ALPHA = 0.50f;
constexpr float VELOCITY_FILTER_ALPHA = 0.70f;

VL53L4CD tof(&Wire, XSHUT_PIN);

enum class TestState : uint8_t {
  IDLE,
  BASELINE,
  MOVE_TO_OFFSET,
  READY_LATCHED,
  COUNTDOWN,
  RECORDING
};

TestState testState = TestState::IDLE;

// Sensor/filter values.
uint16_t latestRawMm = 0;
float latestMedianMm = 0.0f;
float filteredPositionMm = 0.0f;
float previousFilteredPositionMm = 0.0f;
float filteredVelocityMmS = 0.0f;
bool latestDistanceValid = false;
bool positionFilterInitialised = false;
bool velocityFilterInitialised = false;
uint32_t previousPositionUs = 0;
uint32_t latestValidDistanceMs = 0;
uint32_t lastSensorDataMs = 0;
uint16_t medianWindow[3] = {0, 0, 0};
uint8_t medianCount = 0;
uint8_t medianWriteIndex = 0;

// Baseline statistics.
uint32_t baselineStartMs = 0;
uint32_t baselineCount = 0;
double baselineRawMeanMm = 0.0;
double baselineRawM2 = 0.0;
double baselineFilteredMeanMm = 0.0;
double baselineFilteredM2 = 0.0;
float baselineRawStdMm = 0.0f;
float baselineFilteredStdMm = 0.0f;
float restReferenceMm = 0.0f;

// Initial-condition preparation.
float requestedOffsetMm = DEFAULT_OFFSET_MM;
float targetDistanceMm = 0.0f;
uint8_t readyStableCount = 0;
uint32_t lastGuideMs = 0;
float readyLatchedOffsetMm = 0.0f;

// Countdown.
uint32_t countdownStartMs = 0;
uint8_t lastCountdownNumber = 0;

// Recording and result statistics.
uint32_t recordStartUs = 0;
uint32_t previousRecordSampleUs = 0;
uint32_t firstRecordSampleUs = 0;
uint32_t lastRecordSampleUs = 0;
uint32_t recordSampleNumber = 0;
uint32_t validRecordCount = 0;
uint32_t invalidRecordCount = 0;
float heldOffsetMm = 0.0f;
float minimumDisplacementMm = 0.0f;
float maximumDisplacementMm = 0.0f;
float maximumAbsoluteVelocityMmS = 0.0f;
bool motionDetected = false;
uint32_t motionDetectedUs = 0;

float displacementAt0p5sMm = NAN;
float displacementAt1sMm = NAN;
float displacementAt2sMm = NAN;
float displacementAt5sMm = NAN;
double finalDisplacementSum = 0.0;
double finalDisplacementSquaredSum = 0.0;
uint32_t finalDisplacementCount = 0;

// ============================================================
// Safety and filtering
// ============================================================

void disableMotorOutputs()
{
  digitalWrite(RPWM_PIN, LOW);
  digitalWrite(LPWM_PIN, LOW);
  digitalWrite(R_EN_PIN, LOW);
  digitalWrite(L_EN_PIN, LOW);
}

const char *stateName(TestState state)
{
  switch (state) {
    case TestState::BASELINE:       return "BASELINE";
    case TestState::MOVE_TO_OFFSET: return "MOVE_TO_OFFSET";
    case TestState::READY_LATCHED:  return "READY_LATCHED";
    case TestState::COUNTDOWN:      return "COUNTDOWN";
    case TestState::RECORDING:      return "RECORDING";
    default:                        return "IDLE";
  }
}

void resetFilters()
{
  medianWindow[0] = 0;
  medianWindow[1] = 0;
  medianWindow[2] = 0;
  medianCount = 0;
  medianWriteIndex = 0;
  positionFilterInitialised = false;
  velocityFilterInitialised = false;
  filteredPositionMm = 0.0f;
  previousFilteredPositionMm = 0.0f;
  filteredVelocityMmS = 0.0f;
  previousPositionUs = 0;
}

float updateMedianFilter(uint16_t newDistanceMm)
{
  medianWindow[medianWriteIndex] = newDistanceMm;
  medianWriteIndex = (medianWriteIndex + 1) % 3;
  if (medianCount < 3) medianCount++;

  if (medianCount == 1) return static_cast<float>(medianWindow[0]);
  if (medianCount == 2) {
    return 0.5f * (static_cast<float>(medianWindow[0])
                   + static_cast<float>(medianWindow[1]));
  }

  uint16_t a = medianWindow[0];
  uint16_t b = medianWindow[1];
  uint16_t c = medianWindow[2];
  if (a > b) { const uint16_t t = a; a = b; b = t; }
  if (b > c) { const uint16_t t = b; b = c; c = t; }
  if (a > b) { const uint16_t t = a; a = b; b = t; }
  return static_cast<float>(b);
}

void updateMotionEstimate(uint16_t rawDistanceMm, uint32_t nowUs)
{
  latestMedianMm = updateMedianFilter(rawDistanceMm);
  if (!positionFilterInitialised) {
    filteredPositionMm = latestMedianMm;
    previousFilteredPositionMm = filteredPositionMm;
    filteredVelocityMmS = 0.0f;
    previousPositionUs = nowUs;
    positionFilterInitialised = true;
    velocityFilterInitialised = false;
    return;
  }

  filteredPositionMm =
      POSITION_FILTER_ALPHA * filteredPositionMm
      + (1.0f - POSITION_FILTER_ALPHA) * latestMedianMm;

  const uint32_t dtUs = nowUs - previousPositionUs;
  if (dtUs > 0) {
    const float dtSeconds = static_cast<float>(dtUs) * 1.0e-6f;
    const float rawVelocityMmS =
        (filteredPositionMm - previousFilteredPositionMm) / dtSeconds;
    if (!velocityFilterInitialised) {
      filteredVelocityMmS = rawVelocityMmS;
      velocityFilterInitialised = true;
    } else {
      filteredVelocityMmS =
          VELOCITY_FILTER_ALPHA * filteredVelocityMmS
          + (1.0f - VELOCITY_FILTER_ALPHA) * rawVelocityMmS;
    }
  }
  previousFilteredPositionMm = filteredPositionMm;
  previousPositionUs = nowUs;
}

float currentDisplacementMm()
{
  return filteredPositionMm - restReferenceMm;
}

// ============================================================
// Baseline and preparation
// ============================================================

void updateWelford(double value, uint32_t count,
                   double &mean, double &m2)
{
  const double delta = value - mean;
  mean += delta / static_cast<double>(count);
  const double delta2 = value - mean;
  m2 += delta * delta2;
}

void resetBaselineStatistics()
{
  baselineCount = 0;
  baselineRawMeanMm = 0.0;
  baselineRawM2 = 0.0;
  baselineFilteredMeanMm = 0.0;
  baselineFilteredM2 = 0.0;
  baselineRawStdMm = 0.0f;
  baselineFilteredStdMm = 0.0f;
  restReferenceMm = 0.0f;
}

void updateBaselineStatistics()
{
  baselineCount++;
  updateWelford(static_cast<double>(latestRawMm), baselineCount,
                baselineRawMeanMm, baselineRawM2);
  updateWelford(static_cast<double>(filteredPositionMm), baselineCount,
                baselineFilteredMeanMm, baselineFilteredM2);
}

void returnToIdle()
{
  disableMotorOutputs();
  testState = TestState::IDLE;
  readyStableCount = 0;
}

void cancelPreparation(const char *reason)
{
  disableMotorOutputs();
  Serial.print("# TEST_CANCELLED,reason=");
  Serial.println(reason);
  returnToIdle();
}

void beginBaseline(float offsetMm)
{
  if (testState != TestState::IDLE) {
    Serial.println("# COMMAND_REJECTED,reason=test_already_active");
    return;
  }
  if (!latestDistanceValid
      || millis() - latestValidDistanceMs > SENSOR_TIMEOUT_MS) {
    Serial.println("# COMMAND_REJECTED,reason=no_recent_valid_distance");
    return;
  }
  if (fabsf(filteredPositionMm - EMPIRICAL_CENTRE_MM)
      > CENTRE_START_TOLERANCE_MM) {
    Serial.print("# COMMAND_REJECTED,reason=place_cart_near_68p457_mm,"
                 "filtered_mm=");
    Serial.println(filteredPositionMm, 3);
    return;
  }
  const float magnitude = fabsf(offsetMm);
  if (magnitude < MIN_OFFSET_MAGNITUDE_MM
      || magnitude > MAX_OFFSET_MAGNITUDE_MM) {
    Serial.println("# COMMAND_REJECTED,offset_allowed_mm=+/-5_to_+/-15");
    return;
  }

  requestedOffsetMm = offsetMm;
  resetBaselineStatistics();
  resetFilters();
  baselineStartMs = millis();
  testState = TestState::BASELINE;

  Serial.print("# TEST_PROTOCOL,section=6.2.3,configuration="
               "belt_connected_motor_unpowered,motor_12v=off,"
               "requested_offset_mm=");
  Serial.println(requestedOffsetMm, 3);
  Serial.print("# BASELINE_STARTED,duration_ms=");
  Serial.print(BASELINE_DURATION_MS);
  Serial.print(",warmup_ms=");
  Serial.println(BASELINE_WARMUP_MS);
  Serial.println("# Remove your hand and keep the centred cart stationary.");
}

void finishBaseline()
{
  if (baselineCount < 100) {
    cancelPreparation("insufficient_baseline_samples");
    return;
  }

  restReferenceMm = static_cast<float>(baselineFilteredMeanMm);
  baselineRawStdMm = static_cast<float>(sqrt(
      baselineRawM2 / static_cast<double>(baselineCount - 1)));
  baselineFilteredStdMm = static_cast<float>(sqrt(
      baselineFilteredM2 / static_cast<double>(baselineCount - 1)));

  if (fabsf(restReferenceMm - EMPIRICAL_CENTRE_MM)
      > CENTRE_START_TOLERANCE_MM) {
    cancelPreparation("baseline_reference_not_near_empirical_centre");
    return;
  }

  targetDistanceMm = restReferenceMm + requestedOffsetMm;
  if (targetDistanceMm <= ABSOLUTE_MIN_MM
      || targetDistanceMm >= ABSOLUTE_MAX_MM) {
    cancelPreparation("requested_position_outside_software_limits");
    return;
  }

  readyStableCount = 0;
  lastGuideMs = 0;
  testState = TestState::MOVE_TO_OFFSET;

  Serial.print("# BASELINE_COMPLETE,samples=");
  Serial.print(baselineCount);
  Serial.print(",rest_reference_mm=");
  Serial.print(restReferenceMm, 3);
  Serial.print(",centre_offset_mm=");
  Serial.print(restReferenceMm - EMPIRICAL_CENTRE_MM, 3);
  Serial.print(",raw_std_mm=");
  Serial.print(baselineRawStdMm, 3);
  Serial.print(",filtered_std_mm=");
  Serial.println(baselineFilteredStdMm, 3);
  Serial.print("# MOVE_CART,target_distance_mm=");
  Serial.print(targetDistanceMm, 3);
  Serial.print(",target_displacement_mm=");
  Serial.println(requestedOffsetMm, 3);
  Serial.println("# Move slowly. Do not force the mechanism if resistance is excessive.");
}

void updateOffsetPreparation()
{
  if (testState == TestState::READY_LATCHED) return;
  const float displacementMm = currentDisplacementMm();
  const float errorMm = requestedOffsetMm - displacementMm;

  if (fabsf(errorMm) <= READY_POSITION_TOLERANCE_MM
      && fabsf(filteredVelocityMmS) <= READY_VELOCITY_LIMIT_MM_S) {
    if (readyStableCount < READY_STABLE_SAMPLES) readyStableCount++;
  } else {
    readyStableCount = 0;
  }

  if (millis() - lastGuideMs >= GUIDE_INTERVAL_MS) {
    lastGuideMs = millis();
    Serial.print("# POSITION_GUIDE,displacement_mm=");
    Serial.print(displacementMm, 3);
    Serial.print(",target_mm=");
    Serial.print(requestedOffsetMm, 3);
    Serial.print(",error_mm=");
    Serial.print(errorMm, 3);
    Serial.print(",velocity_mm_s=");
    Serial.print(filteredVelocityMmS, 3);
    Serial.print(",stable_samples=");
    Serial.println(readyStableCount);
  }

  if (readyStableCount >= READY_STABLE_SAMPLES) {
    readyLatchedOffsetMm = displacementMm;
    testState = TestState::READY_LATCHED;
    Serial.print("# READY_LATCHED,displacement_mm=");
    Serial.println(readyLatchedOffsetMm, 3);
    Serial.println("# READY remains latched. Keep holding and send G.");
  }
}

// ============================================================
// Countdown and recording
// ============================================================

void beginCountdown()
{
  if (testState != TestState::READY_LATCHED) {
    Serial.println("# COMMAND_REJECTED,reason=ready_not_latched");
    return;
  }
  countdownStartMs = millis();
  lastCountdownNumber = 3;
  testState = TestState::COUNTDOWN;
  Serial.println("# Continue holding. Release only at RELEASE_NOW.");
  Serial.println("# COUNTDOWN,3");
}

void resetRecordingStatistics()
{
  previousRecordSampleUs = 0;
  firstRecordSampleUs = 0;
  lastRecordSampleUs = 0;
  recordSampleNumber = 0;
  validRecordCount = 0;
  invalidRecordCount = 0;
  minimumDisplacementMm = heldOffsetMm;
  maximumDisplacementMm = heldOffsetMm;
  maximumAbsoluteVelocityMmS = fabsf(filteredVelocityMmS);
  motionDetected = false;
  motionDetectedUs = 0;
  displacementAt0p5sMm = NAN;
  displacementAt1sMm = NAN;
  displacementAt2sMm = NAN;
  displacementAt5sMm = NAN;
  finalDisplacementSum = 0.0;
  finalDisplacementSquaredSum = 0.0;
  finalDisplacementCount = 0;
}

void beginRecording()
{
  heldOffsetMm = currentDisplacementMm();
  if (fabsf(heldOffsetMm) < MIN_OFFSET_MAGNITUDE_MM) {
    testState = TestState::READY_LATCHED;
    Serial.println("# COUNTDOWN_CANCELLED,reason=held_offset_below_5_mm");
    Serial.println("# READY remains latched. Reposition and send G again.");
    return;
  }
  resetRecordingStatistics();
  recordStartUs = micros();
  testState = TestState::RECORDING;

  Serial.print("# RECORDING_STARTED,duration_ms=");
  Serial.print(RECORD_DURATION_MS);
  Serial.print(",actual_held_offset_mm=");
  Serial.println(heldOffsetMm, 3);
  Serial.println("# RELEASE_NOW");
  Serial.println(
      "sample,time_us,dt_us,raw_mm,median_mm,filtered_mm,"
      "displacement_mm,velocity_mm_s,motion_detected,range_status");
}

void updateCountdown()
{
  if (testState != TestState::COUNTDOWN) return;
  const uint32_t elapsedMs = millis() - countdownStartMs;
  uint8_t number = 0;
  if (elapsedMs < 1000) number = 3;
  else if (elapsedMs < 2000) number = 2;
  else if (elapsedMs < COUNTDOWN_DURATION_MS) number = 1;

  if (number > 0 && number != lastCountdownNumber) {
    lastCountdownNumber = number;
    Serial.print("# COUNTDOWN,");
    Serial.println(number);
  }
  if (elapsedMs >= COUNTDOWN_DURATION_MS) beginRecording();
}

void captureSnapshots(uint32_t relativeTimeUs, float displacementMm)
{
  if (isnan(displacementAt0p5sMm) && relativeTimeUs >= 500000UL) {
    displacementAt0p5sMm = displacementMm;
  }
  if (isnan(displacementAt1sMm) && relativeTimeUs >= 1000000UL) {
    displacementAt1sMm = displacementMm;
  }
  if (isnan(displacementAt2sMm) && relativeTimeUs >= 2000000UL) {
    displacementAt2sMm = displacementMm;
  }
  if (isnan(displacementAt5sMm) && relativeTimeUs >= 5000000UL) {
    displacementAt5sMm = displacementMm;
  }
  if (relativeTimeUs >= 9000000UL) {
    finalDisplacementCount++;
    finalDisplacementSum += displacementMm;
    finalDisplacementSquaredSum +=
        static_cast<double>(displacementMm) * displacementMm;
  }
}

void printRecordingRow(uint32_t nowUs, uint8_t rangeStatus)
{
  const uint32_t relativeTimeUs = nowUs - recordStartUs;
  const uint32_t dtUs = (previousRecordSampleUs == 0)
      ? 0 : nowUs - previousRecordSampleUs;
  previousRecordSampleUs = nowUs;
  if (firstRecordSampleUs == 0) firstRecordSampleUs = nowUs;
  lastRecordSampleUs = nowUs;

  const float displacementMm = currentDisplacementMm();
  recordSampleNumber++;
  validRecordCount++;
  if (displacementMm < minimumDisplacementMm) minimumDisplacementMm = displacementMm;
  if (displacementMm > maximumDisplacementMm) maximumDisplacementMm = displacementMm;
  if (fabsf(filteredVelocityMmS) > maximumAbsoluteVelocityMmS) {
    maximumAbsoluteVelocityMmS = fabsf(filteredVelocityMmS);
  }

  if (!motionDetected) {
    const bool positionChanged =
        fabsf(displacementMm - heldOffsetMm) >= MOTION_POSITION_CHANGE_MM;
    const bool movingTowardReference =
        (heldOffsetMm > 0.0f
             && filteredVelocityMmS < -MOTION_VELOCITY_THRESHOLD_MM_S)
        || (heldOffsetMm < 0.0f
             && filteredVelocityMmS > MOTION_VELOCITY_THRESHOLD_MM_S);
    if (positionChanged && movingTowardReference) {
      motionDetected = true;
      motionDetectedUs = relativeTimeUs;
      Serial.print("# MOTION_DETECTED,time_us=");
      Serial.println(motionDetectedUs);
    }
  }

  captureSnapshots(relativeTimeUs, displacementMm);

  Serial.print(recordSampleNumber);
  Serial.print(',');
  Serial.print(relativeTimeUs);
  Serial.print(',');
  Serial.print(dtUs);
  Serial.print(',');
  Serial.print(latestRawMm);
  Serial.print(',');
  Serial.print(latestMedianMm, 3);
  Serial.print(',');
  Serial.print(filteredPositionMm, 3);
  Serial.print(',');
  Serial.print(displacementMm, 3);
  Serial.print(',');
  Serial.print(filteredVelocityMmS, 3);
  Serial.print(',');
  Serial.print(motionDetected ? 1 : 0);
  Serial.print(',');
  Serial.println(rangeStatus);
}

void printSummary(const char *reason)
{
  const uint32_t totalCount = validRecordCount + invalidRecordCount;
  const float validPercent = totalCount > 0
      ? 100.0f * static_cast<float>(validRecordCount)
          / static_cast<float>(totalCount) : 0.0f;
  const float sampleRateHz =
      (validRecordCount > 1 && lastRecordSampleUs > firstRecordSampleUs)
      ? static_cast<float>(validRecordCount - 1) * 1.0e6f
          / static_cast<float>(lastRecordSampleUs - firstRecordSampleUs)
      : 0.0f;
  const float finalMeanMm = finalDisplacementCount > 0
      ? static_cast<float>(finalDisplacementSum / finalDisplacementCount)
      : NAN;
  float finalStdMm = NAN;
  if (finalDisplacementCount > 1) {
    const double variance =
        (finalDisplacementSquaredSum
         - finalDisplacementSum * finalDisplacementSum
             / finalDisplacementCount)
        / static_cast<double>(finalDisplacementCount - 1);
    finalStdMm = static_cast<float>(sqrt(fmax(0.0, variance)));
  }
  const float recoveryPercent =
      (!isnan(finalMeanMm) && fabsf(heldOffsetMm) > 0.01f)
      ? 100.0f * (1.0f - fabsf(finalMeanMm) / fabsf(heldOffsetMm))
      : NAN;

  Serial.print("# SUMMARY,section=6.2.3,configuration="
               "belt_connected_motor_unpowered,reason=");
  Serial.print(reason);
  Serial.print(",rest_reference_mm=");
  Serial.print(restReferenceMm, 3);
  Serial.print(",baseline_raw_std_mm=");
  Serial.print(baselineRawStdMm, 3);
  Serial.print(",baseline_filtered_std_mm=");
  Serial.print(baselineFilteredStdMm, 3);
  Serial.print(",requested_offset_mm=");
  Serial.print(requestedOffsetMm, 3);
  Serial.print(",held_offset_mm=");
  Serial.print(heldOffsetMm, 3);
  Serial.print(",valid=");
  Serial.print(validRecordCount);
  Serial.print(",invalid=");
  Serial.print(invalidRecordCount);
  Serial.print(",valid_percent=");
  Serial.print(validPercent, 2);
  Serial.print(",sample_rate_hz=");
  Serial.print(sampleRateHz, 2);
  Serial.print(",min_displacement_mm=");
  Serial.print(minimumDisplacementMm, 3);
  Serial.print(",max_displacement_mm=");
  Serial.print(maximumDisplacementMm, 3);
  Serial.print(",max_abs_velocity_mm_s=");
  Serial.print(maximumAbsoluteVelocityMmS, 3);
  Serial.print(",motion_detected=");
  Serial.print(motionDetected ? 1 : 0);
  Serial.print(",motion_detected_us=");
  Serial.print(motionDetected ? motionDetectedUs : 0);
  Serial.print(",x_0p5s_mm=");
  Serial.print(displacementAt0p5sMm, 3);
  Serial.print(",x_1s_mm=");
  Serial.print(displacementAt1sMm, 3);
  Serial.print(",x_2s_mm=");
  Serial.print(displacementAt2sMm, 3);
  Serial.print(",x_5s_mm=");
  Serial.print(displacementAt5sMm, 3);
  Serial.print(",final_mean_mm=");
  Serial.print(finalMeanMm, 3);
  Serial.print(",final_std_mm=");
  Serial.print(finalStdMm, 3);
  Serial.print(",recovery_percent=");
  Serial.println(recoveryPercent, 2);
}

void finishRecording(const char *reason)
{
  disableMotorOutputs();
  printSummary(reason);
  returnToIdle();
  Serial.println("# TEST_COMPLETE,motor_outputs=disabled");
}

// ============================================================
// Serial interface
// ============================================================

void printStatus()
{
  Serial.print("# STATUS,state=");
  Serial.print(stateName(testState));
  Serial.print(",distance_valid=");
  Serial.print(latestDistanceValid ? 1 : 0);
  Serial.print(",filtered_mm=");
  Serial.print(filteredPositionMm, 3);
  Serial.print(",centre_error_mm=");
  Serial.print(filteredPositionMm - EMPIRICAL_CENTRE_MM, 3);
  Serial.print(",rest_reference_mm=");
  Serial.print(restReferenceMm, 3);
  Serial.print(",velocity_mm_s=");
  Serial.println(filteredVelocityMmS, 3);
}

void printHelp()
{
  Serial.println();
  Serial.println("=== Section 6.2.3: belt-connected free response ===");
  Serial.println("T 15   -> baseline near 68.457 mm, then prepare +15 mm");
  Serial.println("T -15  -> baseline near 68.457 mm, then prepare -15 mm");
  Serial.println("G      -> after READY_LATCHED, countdown and record 10 s");
  Serial.println("S      -> stop/cancel");
  Serial.println("D      -> status");
  Serial.println("H      -> help");
  Serial.println("Belt connected and tensioned; motor 12 V supply OFF.");
  Serial.println("Serial: 115200 baud, Newline.");
  Serial.println();
}

void processCommand(String command)
{
  command.trim();
  command.toUpperCase();
  if (command.length() == 0) return;
  const char action = command.charAt(0);

  if (action == 'H') { printHelp(); return; }
  if (action == 'D') { printStatus(); return; }
  if (action == 'G') { beginCountdown(); return; }
  if (action == 'S') {
    if (testState == TestState::RECORDING) {
      finishRecording("manual_stop");
    } else if (testState == TestState::IDLE) {
      disableMotorOutputs();
      Serial.println("# ALREADY_IDLE,motor_outputs=disabled");
    } else {
      cancelPreparation("manual_cancel");
    }
    return;
  }
  if (action == 'T') {
    float offsetMm = command.substring(1).toFloat();
    if (fabsf(offsetMm) < 0.01f) offsetMm = DEFAULT_OFFSET_MM;
    beginBaseline(offsetMm);
    return;
  }
  Serial.println("# INVALID_COMMAND,use=T_offset,G,S,D_or_H");
}

// ============================================================
// Sensor and Arduino entry points
// ============================================================

void processValidSample(uint32_t nowUs, uint8_t rangeStatus)
{
  if (filteredPositionMm <= ABSOLUTE_MIN_MM
      || filteredPositionMm >= ABSOLUTE_MAX_MM) {
    if (testState == TestState::RECORDING) {
      finishRecording("software_position_limit");
    } else if (testState != TestState::IDLE) {
      cancelPreparation("software_position_limit");
    }
    return;
  }

  if (testState == TestState::BASELINE) {
    const uint32_t elapsedMs = millis() - baselineStartMs;
    if (elapsedMs >= BASELINE_WARMUP_MS) updateBaselineStatistics();
    if (elapsedMs >= BASELINE_DURATION_MS) finishBaseline();
  } else if (testState == TestState::MOVE_TO_OFFSET
             || testState == TestState::READY_LATCHED) {
    updateOffsetPreparation();
  } else if (testState == TestState::RECORDING) {
    printRecordingRow(nowUs, rangeStatus);
  }
}

void pollSensor()
{
  uint8_t dataReady = 0;
  const uint8_t checkStatus = tof.VL53L4CD_CheckForDataReady(&dataReady);
  if (checkStatus != 0) {
    latestDistanceValid = false;
    if (testState == TestState::RECORDING) invalidRecordCount++;
    return;
  }
  if (dataReady == 0) return;

  VL53L4CD_Result_t result;
  const uint8_t readStatus = tof.VL53L4CD_GetResult(&result);
  const uint8_t clearStatus = tof.VL53L4CD_ClearInterrupt();
  lastSensorDataMs = millis();
  if (readStatus != 0 || clearStatus != 0 || result.range_status != 0) {
    latestDistanceValid = false;
    if (testState == TestState::RECORDING) invalidRecordCount++;
    return;
  }

  const uint32_t nowUs = micros();
  latestRawMm = result.distance_mm;
  updateMotionEstimate(latestRawMm, nowUs);
  latestDistanceValid = true;
  latestValidDistanceMs = millis();
  processValidSample(nowUs, result.range_status);
}

void stopWithFatalError(const char *message, uint8_t code)
{
  disableMotorOutputs();
  Serial.print("# FATAL_ERROR,message=");
  Serial.print(message);
  Serial.print(",code=");
  Serial.println(code);
  while (true) {
    disableMotorOutputs();
    delay(1000);
  }
}

void setup()
{
  Serial.begin(115200);
  Serial.setTimeout(50);
  delay(500);

  pinMode(RPWM_PIN, OUTPUT);
  pinMode(LPWM_PIN, OUTPUT);
  pinMode(R_EN_PIN, OUTPUT);
  pinMode(L_EN_PIN, OUTPUT);
  disableMotorOutputs();
  Serial.println("# BOOT,motor_outputs=disabled");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  tof.begin();
  uint8_t status = tof.InitSensor();
  if (status != 0) stopWithFatalError("sensor_initialisation_failed", status);
  status = tof.VL53L4CD_SetRangeTiming(
      TIMING_BUDGET_MS, INTER_MEASUREMENT_MS);
  if (status != 0) stopWithFatalError("set_range_timing_failed", status);
  status = tof.VL53L4CD_StartRanging();
  if (status != 0) stopWithFatalError("start_ranging_failed", status);

  lastSensorDataMs = millis();
  printHelp();
  Serial.println("# SENSOR_STARTED,nominal_rate_hz=50");
  Serial.println("# Place cart near 68.457 mm, remove hand, send D, then T 15.");
}

void loop()
{
  disableMotorOutputs();
  pollSensor();
  updateCountdown();

  if (testState == TestState::RECORDING
      && micros() - recordStartUs >= RECORD_DURATION_MS * 1000UL) {
    finishRecording("completed_10s");
  }
  if (testState != TestState::IDLE
      && millis() - lastSensorDataMs >= SENSOR_TIMEOUT_MS) {
    if (testState == TestState::RECORDING) {
      finishRecording("sensor_timeout");
    } else {
      cancelPreparation("sensor_timeout");
    }
  }
  if (Serial.available() > 0) {
    const String command = Serial.readStringUntil('\n');
    processCommand(command);
  }
  delayMicroseconds(250);
}
