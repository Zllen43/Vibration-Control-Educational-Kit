# 6.4 Motor and Driver Characterisation

## Purpose

Map BTS7960 direction commands and PWM values to observable cart displacement,
identify the command deadband and check directional asymmetry before enabling
closed-loop control.

## Method

- 150 ms motor pulses.
- PWM values: 50, 60, 70, 75, 80 and 90.
- Three trials per PWM value and direction: 36 tests in total.
- RPWM reduced measured sensor distance; LPWM increased it.

The test firmware and complete sweep log are provided in [`firmware`](firmware)
and [`data`](data), respectively.

An earlier partial serial capture began at `test_id=6` and stopped after 626
lines. It was excluded from the evidence set because the complete 36-test sweep
in `motor_driver_sweep_run1.csv` supersedes it.

## Report interpretation

PWM 50 did not reliably overcome the installed deadband; PWM 60 was
intermittent; commands of 70 or above generally produced repeatable motion.
Direction-dependent response remained visible, especially for LPWM at PWM 75.
This is a motor-driver **command characterisation**, not a force calibration,
because no force or torque sensor was used.
