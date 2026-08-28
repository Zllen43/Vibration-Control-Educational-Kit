# Vibration-Control Educational Kit: Chapter 6 Test Evidence

This repository contains the firmware, unprocessed CSV logs and report-ready
figures supporting **Chapter 6: Prototype Testing and Control-System
Development**. The directory names follow the report subsection numbering so
that every experimental claim can be traced to its test program and raw data.

## Hardware and acquisition configuration

- ESP32-WROOM-32E development board
- VL53L4CD time-of-flight displacement sensor
- BTS7960 H-bridge motor driver
- 12 V JGA25-370 geared motor
- Nominal sensor update period: 20 ms (approximately 50 Hz)
- Software operating range: 42--93 mm during driven tests

## Evidence map

| Report subsection | Repository directory | Evidence |
|---|---|---|
| 6.2.1 Installed Spring Stiffness | [`testing/6.2.1-installed-spring-stiffness`](testing/6.2.1-installed-spring-stiffness) | Scope and limitation note |
| 6.2.2 Belt-Disconnected Free Response | [`testing/6.2.2-belt-disconnected-free-response`](testing/6.2.2-belt-disconnected-free-response) | Firmware and six release logs |
| 6.2.3 Belt-Connected Free Response | [`testing/6.2.3-belt-connected-free-response`](testing/6.2.3-belt-connected-free-response) | Firmware and one conclusive release log |
| 6.3 Sensor Calibration and Dynamic Validation | [`testing/6.3-sensor-calibration-and-dynamic-validation`](testing/6.3-sensor-calibration-and-dynamic-validation) | Firmware, static logs and dynamic logs |
| 6.4 Motor and Driver Characterisation | [`testing/6.4-motor-and-driver-characterisation`](testing/6.4-motor-and-driver-characterisation) | Firmware and 36-pulse sweep log |
| 6.5 Control Strategy Revision and Development | [`testing/6.5-control-strategy-revision-and-development`](testing/6.5-control-strategy-revision-and-development) | Four firmware/tuning rounds |
| 6.6 Controlled-Oscillation Results | [`testing/6.6-controlled-oscillation-results`](testing/6.6-controlled-oscillation-results) | Three repeats of each final test |

The original numerical records are preserved. Filenames were normalised only
to remove spaces, leading hash characters and duplicated extensions.

## Reproducibility note

The nominal 40, 70 and 100 mm positions are mechanical test locations, not
externally calibrated absolute distances. The measurements therefore establish
empirical controller coordinates and repeatability. Similarly, the motor sweep
characterises PWM command versus observed displacement; it is not a force
calibration because no force sensor was used.

## Report figures

Vector PDF figures used in the report are provided in
[`report-figures`](report-figures). All quantitative conclusions should be
interpreted together with the limitations described in the subsection README
files.
