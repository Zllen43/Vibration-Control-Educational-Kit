# 6.5 Control Strategy Revision and Development

The mechanical release tests did not provide a repeatable underdamped baseline,
so the control objective was revised from active free-vibration suppression to
closed-loop tracking of prescribed step and sinusoidal displacement references.

The implemented PD-domain relationship was

\[
u = K_p(x_{ref}-x) + K_d(\dot{x}_{ref}-\dot{x}),
\]

where `u` is a PWM-domain command rather than a calibrated force.

## Tuning evidence

| Round | Main modification | Data included | Outcome |
|---|---|---|---|
| 1 | Initial command logic | One +5 mm step, one -5 mm step and one sine run | High actuator activity |
| 2 | Smoother continuous output | One run per command | Visually smoothest, but higher error |
| 3 | 120 ms observation bursts | Final firmware; repeated data stored in Section 6.6 | Selected configuration |
| 4 | Observation reduced to 40 ms | One run per command | More continuity, but higher error and activity |

Round 3 used `Kp = 2.0 PWM/mm`, `Kd = 0.04 PWM/(mm/s)`, PWM 75 tracking
bursts of 50--80 ms and a 120 ms observation interval. It was selected because
it gave the lowest tracking error, motor on-time and direction-switch count,
despite visibly intermittent movement.

Each round directory contains its firmware and, where applicable, its tuning
logs. The final three-repeat Round-3 dataset is stored in
[`../6.6-controlled-oscillation-results`](../6.6-controlled-oscillation-results).
