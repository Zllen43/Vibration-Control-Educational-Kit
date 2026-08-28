#include <Arduino.h>
#include <Wire.h>
#include <vl53l4cd_class.h>
#include <math.h>

// ============================================================
// Section 6.3 - VL53L4CD sensor calibration and dynamic validation
// ESP32-WROOM-32E, STM32duino VL53L4CD library
// ============================================================

// VL53L4CD I2C connections.
constexpr int SDA_PIN = 21;
constexpr int SCL_PIN = 22;
constexpr int XSHUT_PIN = -1;  // XSHUT is not connected.

// BTS7960 pins are forced LOW. Keep the 12 V motor supply OFF.
constexpr int RPWM_PIN = 25;
constexpr int LPWM_PIN = 26;
constexpr int R_EN_PIN = 27;
constexpr int L_EN_PIN = 14;

// Nominal 50 Hz continuous ranging.
constexpr uint32_t TIMING_BUDGET_MS = 20;
constexpr uint32_t INTER_MEASUREMENT_MS = 0;
constexpr uint32_t SENSOR_TIMEOUT_MS = 200;

constexpr uint32_t STATIC_DURATION_MS = 10000;
constexpr uint32_t BASELINE_DURATION_MS = 3000;
constexpr uint32_t DYNAMIC_DURATION_MS = 15000;
constexpr uint32_t DYNAMIC_COUNTDOWN_MS = 3000;

// Empirical equilibrium from the previous calibration. A new B command
// replaces this value with the current measured equilibrium.
constexpr float DEFAULT_REST_REFERENCE_MM = 68.457f;

// Three-sample median, position EMA and differentiated-velocity EMA.
constexpr float POSITION_FILTER_ALPHA = 0.50f;
constexpr float VELOCITY_FILTER_ALPHA = 0.70f;
constexpr uint32_t FILTER_WARMUP_VALID_SAMPLES = 10;

VL53L4CD tof(&Wire, XSHUT_PIN);

enum class TestMode {
  IDLE,
  STATIC_TEST,
  BASELINE_TEST,
  DYNAMIC_COUNTDOWN,
  DYNAMIC_TEST
};

struct RunningStats {
  uint32_t count = 0;
  double mean = 0.0;
  double m2 = 0.0;
  double minimum = 0.0;
  double maximum = 0.0;

  void reset()
  {
    count = 0;
    mean = 0.0;
    m2 = 0.0;
    minimum = 0.0;
    maximum = 0.0;
  }

  void add(double value)
  {
    if (count == 0) {
      minimum = value;
      maximum = value;
    } else {
      if (value < minimum) minimum = value;
      if (value > maximum) maximum = value;
    }

    count++;
    const double delta = value - mean;
    mean += delta / count;
    const double delta2 = value - mean;
    m2 += delta * delta2;
  }

  double standardDeviation() const
  {
    return (count > 1) ? sqrt(m2 / (count - 1)) : 0.0;
  }

  double rmsFromZero() const
  {
    if (count == 0) return 0.0;
    return sqrt((m2 + count * mean * mean) / count);
  }
};

TestMode mode = TestMode::IDLE;
bool sensorRanging = false;

uint32_t testStartMs = 0;
uint32_t testStartUs = 0;
uint32_t lastTestElapsedMs = 0;
uint32_t countdownStartMs = 0;
int lastCountdownNumber = -1;

uint32_t sampleNumber = 0;
uint32_t validCount = 0;
uint32_t invalidCount = 0;
uint32_t validFilterSamples = 0;
uint32_t invalidStreak = 0;
uint32_t maximumInvalidStreak = 0;
uint32_t lastSampleUs = 0;
uint32_t lastValidPositionUs = 0;
uint32_t lastDataMs = 0;
uint32_t lastTimeoutReportMs = 0;

uint16_t medianWindow[3] = {0, 0, 0};
uint8_t medianCount = 0;
uint8_t medianWriteIndex = 0;

bool positionFilterInitialised = false;
bool velocityFilterInitialised = false;
float previousFilteredPositionMm = 0.0f;
float filteredPositionMm = 0.0f;
float filteredVelocityMmS = 0.0f;

float restReferenceMm = DEFAULT_REST_REFERENCE_MM;
bool restReferenceMeasuredThisSession = false;
bool staticReferenceValid = false;
float staticReferenceMm = 0.0f;

RunningStats rawDistanceStats;
RunningStats filteredDistanceStats;
RunningStats velocityStats;
RunningStats sampleIntervalStats;
RunningStats signalStats;

String serialLine;

const char *modeName(TestMode value)
{
  switch (value) {
    case TestMode::STATIC_TEST: return "static";
    case TestMode::BASELINE_TEST: return "baseline";
    case TestMode::DYNAMIC_COUNTDOWN: return "dynamic_countdown";
    case TestMode::DYNAMIC_TEST: return "dynamic";
    default: return "idle";
  }
}

void initialiseMotorDisabledPins()
{
  pinMode(RPWM_PIN, OUTPUT);
  pinMode(LPWM_PIN, OUTPUT);
  pinMode(R_EN_PIN, OUTPUT);
  pinMode(L_EN_PIN, OUTPUT);
  digitalWrite(RPWM_PIN, LOW);
  digitalWrite(LPWM_PIN, LOW);
  digitalWrite(R_EN_PIN, LOW);
  digitalWrite(L_EN_PIN, LOW);
}

void forceMotorDisabled()
{
  digitalWrite(RPWM_PIN, LOW);
  digitalWrite(LPWM_PIN, LOW);
  digitalWrite(R_EN_PIN, LOW);
  digitalWrite(L_EN_PIN, LOW);
}

void fatalError(const char *message, uint8_t code)
{
  forceMotorDisabled();
  Serial.print("# FATAL_ERROR,message=");
  Serial.print(message);
  Serial.print(",code=");
  Serial.println(code);
  while (true) delay(1000);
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

void resetTestData()
{
  sampleNumber = 0;
  validCount = 0;
  invalidCount = 0;
  validFilterSamples = 0;
  invalidStreak = 0;
  maximumInvalidStreak = 0;
  lastSampleUs = 0;
  lastValidPositionUs = 0;
  lastDataMs = millis();
  lastTimeoutReportMs = 0;

  medianWindow[0] = 0;
  medianWindow[1] = 0;
  medianWindow[2] = 0;
  medianCount = 0;
  medianWriteIndex = 0;

  positionFilterInitialised = false;
  velocityFilterInitialised = false;
  previousFilteredPositionMm = 0.0f;
  filteredPositionMm = 0.0f;
  filteredVelocityMmS = 0.0f;

  rawDistanceStats.reset();
  filteredDistanceStats.reset();
  velocityStats.reset();
  sampleIntervalStats.reset();
  signalStats.reset();
}

bool startSensor()
{
  if (sensorRanging) return true;
  const uint8_t status = tof.VL53L4CD_StartRanging();
  if (status != 0) {
    Serial.print("# START_ERROR,code=");
    Serial.println(status);
    return false;
  }
  sensorRanging = true;
  return true;
}

void stopSensor()
{
  if (!sensorRanging) return;
  const uint8_t status = tof.VL53L4CD_StopRanging();
  sensorRanging = false;
  if (status != 0) {
    Serial.print("# STOP_ERROR,code=");
    Serial.println(status);
  }
}

void printCsvHeader()
{
  Serial.println(
      "sample,time_us,dt_us,raw_mm,median_mm,filtered_mm,"
      "displacement_mm,velocity_unfiltered_mm_s,"
      "velocity_filtered_mm_s,filter_warmup,range_status,"
      "signal_kcps_per_spad");
}

void printSummary(TestMode completedMode, uint32_t elapsedMs,
                  const char *reason)
{
  const uint32_t totalCount = validCount + invalidCount;
  const double validPercent =
      (totalCount > 0) ? 100.0 * validCount / totalCount : 0.0;
  const double sampleRateHz =
      (elapsedMs > 0) ? 1000.0 * totalCount / elapsedMs : 0.0;
  const double filteredSpan =
      (filteredDistanceStats.count > 0)
          ? filteredDistanceStats.maximum - filteredDistanceStats.minimum
          : 0.0;

  Serial.print("# SUMMARY,section=6.3,test=");
  Serial.print(modeName(completedMode));
  Serial.print(",reason=");
  Serial.print(reason);
  Serial.print(",elapsed_s=");
  Serial.print(elapsedMs / 1000.0, 3);
  Serial.print(",valid=");
  Serial.print(validCount);
  Serial.print(",invalid=");
  Serial.print(invalidCount);
  Serial.print(",valid_percent=");
  Serial.print(validPercent, 2);
  Serial.print(",sample_rate_hz=");
  Serial.print(sampleRateHz, 2);
  Serial.print(",dt_mean_us=");
  Serial.print(sampleIntervalStats.mean, 1);
  Serial.print(",dt_std_us=");
  Serial.print(sampleIntervalStats.standardDeviation(), 1);
  Serial.print(",max_invalid_streak=");
  Serial.print(maximumInvalidStreak);
  Serial.print(",raw_mean_mm=");
  Serial.print(rawDistanceStats.mean, 3);
  Serial.print(",raw_std_mm=");
  Serial.print(rawDistanceStats.standardDeviation(), 3);
  Serial.print(",filtered_mean_mm=");
  Serial.print(filteredDistanceStats.mean, 3);
  Serial.print(",filtered_std_mm=");
  Serial.print(filteredDistanceStats.standardDeviation(), 3);
  Serial.print(",filtered_min_mm=");
  Serial.print(filteredDistanceStats.minimum, 3);
  Serial.print(",filtered_max_mm=");
  Serial.print(filteredDistanceStats.maximum, 3);
  Serial.print(",filtered_span_mm=");
  Serial.print(filteredSpan, 3);
  Serial.print(",velocity_mean_mm_s=");
  Serial.print(velocityStats.mean, 3);
  Serial.print(",velocity_std_mm_s=");
  Serial.print(velocityStats.standardDeviation(), 3);
  Serial.print(",velocity_rms_mm_s=");
  Serial.print(velocityStats.rmsFromZero(), 3);
  Serial.print(",max_abs_velocity_mm_s=");
  const double maxAbsVelocity =
      (velocityStats.count > 0)
          ? fmax(fabs(velocityStats.minimum), fabs(velocityStats.maximum))
          : 0.0;
  Serial.print(maxAbsVelocity, 3);
  Serial.print(",signal_mean_kcps_per_spad=");
  Serial.print(signalStats.mean, 2);
  Serial.print(",rest_reference_mm=");
  Serial.print(restReferenceMm, 3);

  if (completedMode == TestMode::STATIC_TEST) {
    Serial.print(",reference_valid=");
    Serial.print(staticReferenceValid ? 1 : 0);
    if (staticReferenceValid) {
      Serial.print(",reference_mm=");
      Serial.print(staticReferenceMm, 3);
      Serial.print(",mean_error_mm=");
      Serial.print(rawDistanceStats.mean - staticReferenceMm, 3);
    }
  }
  Serial.println();
}

void beginMeasurement(TestMode newMode)
{
  stopSensor();
  resetTestData();
  if (!startSensor()) {
    mode = TestMode::IDLE;
    return;
  }

  mode = newMode;
  testStartMs = millis();
  testStartUs = micros();
  lastDataMs = testStartMs;

  Serial.print("# TEST_STARTED,section=6.3,test=");
  Serial.print(modeName(mode));
  Serial.print(",duration_s=");
  if (mode == TestMode::STATIC_TEST) {
    Serial.print(STATIC_DURATION_MS / 1000.0, 3);
  } else if (mode == TestMode::BASELINE_TEST) {
    Serial.print(BASELINE_DURATION_MS / 1000.0, 3);
  } else {
    Serial.print(DYNAMIC_DURATION_MS / 1000.0, 3);
  }
  Serial.println(",nominal_rate_hz=50,motor_outputs=disabled");
  printCsvHeader();
}

void finishMeasurement(const char *reason)
{
  if (mode != TestMode::STATIC_TEST
      && mode != TestMode::BASELINE_TEST
      && mode != TestMode::DYNAMIC_TEST) {
    Serial.println("# NO_ACTIVE_MEASUREMENT");
    return;
  }

  const TestMode completedMode = mode;
  lastTestElapsedMs = millis() - testStartMs;
  stopSensor();

  if (completedMode == TestMode::BASELINE_TEST
      && filteredDistanceStats.count >= 50) {
    restReferenceMm = static_cast<float>(filteredDistanceStats.mean);
    restReferenceMeasuredThisSession = true;
  }

  printSummary(completedMode, lastTestElapsedMs, reason);

  if (completedMode == TestMode::BASELINE_TEST) {
    if (restReferenceMeasuredThisSession) {
      Serial.print("# BASELINE_SET,rest_reference_mm=");
      Serial.println(restReferenceMm, 3);
    } else {
      Serial.println("# BASELINE_REJECTED,reason=insufficient_valid_samples");
    }
  }

  mode = TestMode::IDLE;
  Serial.println("# TEST_COMPLETE");
}

void startStaticTest(const String &argument)
{
  staticReferenceValid = false;
  staticReferenceMm = 0.0f;

  String valueText = argument;
  valueText.trim();
  if (valueText.length() > 0) {
    const float value = valueText.toFloat();
    if (value <= 0.0f || value > 4000.0f) {
      Serial.println("# COMMAND_ERROR,use=S_or_S_reference_mm");
      return;
    }
    staticReferenceValid = true;
    staticReferenceMm = value;
  }

  beginMeasurement(TestMode::STATIC_TEST);
}

void startDynamicCountdown()
{
  stopSensor();
  mode = TestMode::DYNAMIC_COUNTDOWN;
  countdownStartMs = millis();
  lastCountdownNumber = 3;
  Serial.print("# DYNAMIC_PREPARE,rest_reference_mm=");
  Serial.print(restReferenceMm, 3);
  Serial.print(",reference_source=");
  Serial.println(restReferenceMeasuredThisSession ? "measured_baseline" : "default");
  Serial.println("# Move the cart manually only after MOVE_NOW.");
  Serial.println("# COUNTDOWN,3");
}

void cancelCurrentTest()
{
  if (mode == TestMode::IDLE) {
    Serial.println("# ALREADY_IDLE");
    return;
  }

  if (mode == TestMode::DYNAMIC_COUNTDOWN) {
    mode = TestMode::IDLE;
    Serial.println("# COUNTDOWN_CANCELLED");
    return;
  }

  finishMeasurement("manual_stop");
}

void printHelp()
{
  Serial.println("# COMMANDS");
  Serial.println("# B       = 3 s equilibrium baseline; keep cart stationary");
  Serial.println("# S       = 10 s static repeatability test; no accuracy reference");
  Serial.println("# S 70.0  = 10 s static test with independently measured reference");
  Serial.println("# D       = 3 s countdown then 15 s manual dynamic test");
  Serial.println("# P       = print an interim summary during measurement");
  Serial.println("# X       = stop/cancel the current test");
  Serial.println("# H       = print this help");
}

void processCommand(String line)
{
  line.trim();
  if (line.length() == 0) return;

  const char command = toupper(line.charAt(0));

  if (command == 'X') {
    cancelCurrentTest();
    return;
  }
  if (command == 'H') {
    printHelp();
    return;
  }
  if (command == 'P') {
    if (mode == TestMode::STATIC_TEST
        || mode == TestMode::BASELINE_TEST
        || mode == TestMode::DYNAMIC_TEST) {
      printSummary(mode, millis() - testStartMs, "interim");
    } else {
      Serial.println("# NO_ACTIVE_MEASUREMENT");
    }
    return;
  }

  if (mode != TestMode::IDLE) {
    Serial.println("# BUSY,use_X_to_stop_current_test");
    return;
  }

  if (command == 'B') {
    beginMeasurement(TestMode::BASELINE_TEST);
  } else if (command == 'S') {
    startStaticTest(line.substring(1));
  } else if (command == 'D') {
    startDynamicCountdown();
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

void updateDynamicCountdown()
{
  if (mode != TestMode::DYNAMIC_COUNTDOWN) return;

  const uint32_t elapsed = millis() - countdownStartMs;
  if (elapsed >= DYNAMIC_COUNTDOWN_MS) {
    Serial.println("# MOVE_NOW");
    beginMeasurement(TestMode::DYNAMIC_TEST);
    return;
  }

  const int number = 3 - static_cast<int>(elapsed / 1000);
  if (number != lastCountdownNumber && number > 0) {
    lastCountdownNumber = number;
    Serial.print("# COUNTDOWN,");
    Serial.println(number);
  }
}

void acquireMeasurement()
{
  if (!sensorRanging) return;

  uint8_t dataReady = 0;
  const uint8_t checkStatus = tof.VL53L4CD_CheckForDataReady(&dataReady);
  if (checkStatus != 0) {
    if (millis() - lastTimeoutReportMs >= SENSOR_TIMEOUT_MS) {
      Serial.print("# API_ERROR,code=");
      Serial.println(checkStatus);
      lastTimeoutReportMs = millis();
    }
    return;
  }
  if (dataReady == 0) return;

  VL53L4CD_Result_t result;
  const uint8_t getStatus = tof.VL53L4CD_GetResult(&result);
  const uint8_t clearStatus = tof.VL53L4CD_ClearInterrupt();
  if (getStatus != 0 || clearStatus != 0) {
    Serial.print("# READ_ERROR,get=");
    Serial.print(getStatus);
    Serial.print(",clear=");
    Serial.println(clearStatus);
    return;
  }

  const uint32_t nowUs = micros();
  const uint32_t relativeTimeUs = nowUs - testStartUs;
  const uint32_t dtUs = (lastSampleUs == 0) ? 0 : nowUs - lastSampleUs;
  if (dtUs > 0) sampleIntervalStats.add(dtUs);
  lastSampleUs = nowUs;
  lastDataMs = millis();
  sampleNumber++;

  if (result.range_status != 0) {
    invalidCount++;
    invalidStreak++;
    if (invalidStreak > maximumInvalidStreak) {
      maximumInvalidStreak = invalidStreak;
    }

    Serial.print(sampleNumber);
    Serial.print(',');
    Serial.print(relativeTimeUs);
    Serial.print(',');
    Serial.print(dtUs);
    Serial.print(',');
    Serial.print(result.distance_mm);
    Serial.print(",NA,NA,NA,NA,NA,1,");
    Serial.print(result.range_status);
    Serial.print(',');
    Serial.println(result.signal_per_spad_kcps);
    return;
  }

  validCount++;
  invalidStreak = 0;
  rawDistanceStats.add(result.distance_mm);
  signalStats.add(result.signal_per_spad_kcps);

  const float medianDistanceMm = updateMedianFilter(result.distance_mm);
  if (!positionFilterInitialised) {
    filteredPositionMm = medianDistanceMm;
    previousFilteredPositionMm = filteredPositionMm;
    positionFilterInitialised = true;
  } else {
    previousFilteredPositionMm = filteredPositionMm;
    filteredPositionMm =
        POSITION_FILTER_ALPHA * filteredPositionMm
        + (1.0f - POSITION_FILTER_ALPHA) * medianDistanceMm;
  }

  float unfilteredVelocityMmS = 0.0f;
  if (lastValidPositionUs != 0) {
    const float velocityDtS = (nowUs - lastValidPositionUs) * 1.0e-6f;
    if (velocityDtS > 0.0f) {
      unfilteredVelocityMmS =
          (filteredPositionMm - previousFilteredPositionMm) / velocityDtS;
    }

    if (!velocityFilterInitialised) {
      filteredVelocityMmS = unfilteredVelocityMmS;
      velocityFilterInitialised = true;
    } else {
      filteredVelocityMmS =
          VELOCITY_FILTER_ALPHA * filteredVelocityMmS
          + (1.0f - VELOCITY_FILTER_ALPHA) * unfilteredVelocityMmS;
    }
  } else {
    filteredVelocityMmS = 0.0f;
  }
  lastValidPositionUs = nowUs;

  validFilterSamples++;
  const bool warmup = validFilterSamples <= FILTER_WARMUP_VALID_SAMPLES;
  if (!warmup) {
    filteredDistanceStats.add(filteredPositionMm);
    if (velocityFilterInitialised) velocityStats.add(filteredVelocityMmS);
  }

  Serial.print(sampleNumber);
  Serial.print(',');
  Serial.print(relativeTimeUs);
  Serial.print(',');
  Serial.print(dtUs);
  Serial.print(',');
  Serial.print(result.distance_mm);
  Serial.print(',');
  Serial.print(medianDistanceMm, 3);
  Serial.print(',');
  Serial.print(filteredPositionMm, 3);
  Serial.print(',');
  Serial.print(filteredPositionMm - restReferenceMm, 3);
  Serial.print(',');
  Serial.print(unfilteredVelocityMmS, 3);
  Serial.print(',');
  Serial.print(filteredVelocityMmS, 3);
  Serial.print(',');
  Serial.print(warmup ? 1 : 0);
  Serial.print(',');
  Serial.print(result.range_status);
  Serial.print(',');
  Serial.println(result.signal_per_spad_kcps);
}

void setup()
{
  initialiseMotorDisabledPins();
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  tof.begin();

  uint8_t status = tof.InitSensor();
  if (status != 0) fatalError("initialisation_failed", status);

  status = tof.VL53L4CD_SetRangeTiming(
      TIMING_BUDGET_MS, INTER_MEASUREMENT_MS);
  if (status != 0) fatalError("set_range_timing_failed", status);

  Serial.println("# VL53L4CD Section 6.3 sensor validation");
  Serial.println("# Sampling=50_Hz,static=10_s,baseline=3_s,dynamic=15_s");
  Serial.println("# Motor outputs are disabled; keep BTS7960 12 V OFF.");
  Serial.print("# DEFAULT_REST_REFERENCE_MM,");
  Serial.println(restReferenceMm, 3);
  printHelp();
  Serial.println("# READY");
}

void loop()
{
  forceMotorDisabled();
  readSerialCommands();
  updateDynamicCountdown();

  if (mode == TestMode::STATIC_TEST
      && millis() - testStartMs >= STATIC_DURATION_MS) {
    finishMeasurement("automatic_10s");
  } else if (mode == TestMode::BASELINE_TEST
             && millis() - testStartMs >= BASELINE_DURATION_MS) {
    finishMeasurement("automatic_3s");
  } else if (mode == TestMode::DYNAMIC_TEST
             && millis() - testStartMs >= DYNAMIC_DURATION_MS) {
    finishMeasurement("automatic_15s");
  } else {
    acquireMeasurement();
  }

  if (sensorRanging
      && millis() - lastDataMs >= SENSOR_TIMEOUT_MS
      && millis() - lastTimeoutReportMs >= SENSOR_TIMEOUT_MS) {
    Serial.print("# SENSOR_TIMEOUT_MS,");
    Serial.println(millis() - lastDataMs);
    lastTimeoutReportMs = millis();
  }

  delayMicroseconds(250);
}
