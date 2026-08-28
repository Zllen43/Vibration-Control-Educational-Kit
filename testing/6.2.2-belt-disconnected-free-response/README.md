# 6.2.2 Belt-Disconnected Free Response

## Purpose

Determine whether the mechanical cart and spring assembly produced a
repeatable underdamped free response when isolated from the timing belt,
motor and gearbox.

## Method

- Timing belt disconnected and motor power off.
- Cart manually displaced on both sides of the measured equilibrium.
- Three positive and three negative releases.
- Ten-second acquisition at approximately 50 Hz.

The [`firmware`](firmware) directory contains the release-detection and logging
program. The [`data`](data) directory contains all six raw CSV logs.

## Report interpretation

The actual positive and negative held offsets were approximately
`+14.89 +/- 1.66 mm` and `-11.85 +/- 0.35 mm`. The response did not contain
three or more repeatable decaying peaks, so natural period, logarithmic
decrement and damping ratio were not identified. The observed residual motion
was consistent with friction, misalignment, stick-slip and sensor noise.
