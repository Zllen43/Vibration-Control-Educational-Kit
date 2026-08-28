# 6.6 Controlled-Oscillation Results

## Test matrix

The selected Round-3 controller was evaluated using:

- three `+5 mm` step tests;
- three `-5 mm` step tests;
- three `8 mm`, `0.20 Hz` sinusoidal tracking tests.

All nine raw CSV files are provided in [`data`](data). The exact firmware is
[`../6.5-control-strategy-revision-and-development/round-3-selected/firmware/PD_Tracking_Round3_Selected.ino`](../6.5-control-strategy-revision-and-development/round-3-selected/firmware/PD_Tracking_Round3_Selected.ino).

## Principal results

| Test | RMSE (mean +/- SD) | Principal result | Motor on-time |
|---|---:|---|---:|
| +5 mm step | 1.694 +/- 0.259 mm | Final-2 s mean: 4.831 +/- 0.198 mm | 20.58 +/- 2.40% |
| -5 mm step | 1.545 +/- 0.254 mm | Final-2 s mean: -4.745 +/- 0.254 mm | 19.67 +/- 5.32% |
| 8 mm, 0.20 Hz sine | 2.015 +/- 0.136 mm | Fitted amplitude: 7.497 +/- 0.118 mm | 25.94 +/- 0.04% |

The sinusoidal fit gave `93.72 +/- 1.47%` amplitude tracking, a fitted
frequency of `0.2004 +/- 0.0018 Hz` and a phase lag of
`11.61 +/- 1.67 degrees` (`0.161 +/- 0.023 s`).

These tests demonstrate repeatable closed-loop generation and tracking of a
prescribed oscillatory trajectory. They do **not** demonstrate active
suppression of a naturally underdamped free vibration.
