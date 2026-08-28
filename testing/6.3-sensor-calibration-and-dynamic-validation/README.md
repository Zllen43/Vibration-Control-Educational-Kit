# 6.3 Sensor Calibration and Dynamic Validation

## Purpose

Validate the VL53L4CD measurement range, static repeatability, update rate and
continuous operation during slow and fast manual motion. The same program also
evaluated filtered position and differentiated velocity signals.

## Data organisation

- `baseline_run1.csv`: stationary baseline.
- `static_near_run123.csv`: three runs near the nominal 40 mm location.
- `static_centre_run123.csv`: three runs near the nominal 70 mm location.
- `static_far_run123.csv`: three runs near the nominal 100 mm location.
- `dynamic_slow_run1.csv`: slow manual sweep.
- `dynamic_fast_run1.csv`: fast manual sweep.

The acquisition program is in [`firmware`](firmware), and all logs are in
[`data`](data).

## Report interpretation

The empirical mean coordinates were approximately 36.30, 66.85 and 97.72 mm,
giving a measured span of about 61.4 mm. All logged range-status values were
valid, with update rates close to 50.6 Hz. Dynamic output remained continuous,
but differentiated velocity amplified residual ranging noise; this motivated
additional filtering and restricted motor commands in the closed-loop program.

These results describe empirical controller coordinates. They are not an
absolute-accuracy calibration because the nominal positions were not set using
an external traceable length standard.
