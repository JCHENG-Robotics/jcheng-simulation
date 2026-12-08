# KIC G1.2 — calibration solver validation

Task: `TASK-KIC-20260812-G12-G2R1`  
Synthetic only. No physical observation, robot or controller was used.

## 1. Semantic audit of the G1.1 headline numbers

G1.1 reported `4.9e-4` and `3.4e-4` as maxima without separating units. They
are mixed joint-radian and TCP-metre errors. The G1.2 validation separates them
over 10 synthetic trials at 2e-4 m / 2e-4 rad noise:

| Parameter class | Mean abs | Max abs | P95 abs |
|---|---:|---:|---:|
| Joint zero offset (rad) | 2.85e−4 | 1.48e−3 | 9.89e−4 |
| TCP offset (m) | 9.43e−5 | 2.79e−4 | 2.04e−4 |

The old `4.9e−4` is therefore primarily a joint-radian figure, not a metric
TCP error. A mixed-unit maximum must not be quoted as an accuracy claim.

## 2. Covariance coverage

90 standardized parameter errors (10 trials × 9 parameters, where covariance
was available):

| Interval | Empirical coverage | Ideal Gaussian |
|---|---:|---:|
| 1σ | 0.778 | 0.683 |
| 2σ | 0.989 | 0.954 |
| 3σ | 1.000 | 0.997 |

The covariance is slightly conservative in this synthetic set; 90 samples are
too few for a strong coverage claim. This is not a physical covariance.

## 3. Multi-start consistency

Five starts (zero plus ±10 mrad / ±5 mm perturbations):

- cost 1.60209308e−6 to 1.60209316e−6;
- max joint spread 2.62e−6 rad;
- max TCP spread 3.67e−7 m;
- consistent: **yes**.

## 4. Robust-loss sensitivity

Five outliers in 32 observations at 2e-4 noise:

| Loss | Joint max error | TCP max error | Cost |
|---|---:|---:|---:|
| linear | 1.88e−2 rad | 5.32e−3 m | 2.46e−3 |
| Huber | 1.97e−3 rad | 2.20e−4 m | 2.51e−4 |
| soft_l1 | 2.02e−3 rad | 2.42e−4 m | 2.44e−4 |

Linear least squares is not robust to the injected outliers. Huber and soft_l1
are comparable. The default must not be linear.

## 5. Held-out validation

Fit on 16 poses, evaluate 16 independent synthetic poses:

| Metric | Value |
|---|---:|
| Position RMSE | 0.402 mm |
| Position max | 0.609 mm |
| Orientation RMSE | 0.373 mrad |
| Orientation max | 0.614 mrad |

No refitting on holdout. This is synthetic generalization, not physical.

## 6. Gauge and conditioning

- Fixed-pose base+TCP: rank 6, condition 6.08e15; the low residual is a gauge
  artifact.
- Full orientation diversity: rank 12, condition 74.5; base and TCP separate.
- Position-only base/TCP: rank 3 in the single-pose position Jacobian.
- Fixed-base 9-parameter case: rank 9, condition 45.9.

Covariance is only reported when the rank equals the parameter count. A
machine-precision inverse of an unobservable direction is not reported.

## 7. Observation protocols (synthetic information)

The G1.2 fixed solver/observation code uses the nominal TCP in the information
matrix, including its rotational lever arm.

| Protocol | Poses | Rank | Condition | Max joint σ (rad) | Max TCP σ (m) |
|---|---:|---:|---:|---:|---:|
| minimal | 6 | 9 | 5,813 | 2.28e−2 | 3.92e−3 |
| standard | 20 | 9 | 907 | 2.50e−3 | 4.96e−4 |
| high-confidence | 50 | 9 | 472 | 4.75e−4 | 9.14e−5 |
| minimal position-only | 6 | 8 | 8.76e19 | — | — |
| minimal orientation-only | 6 | 4 | — | — | — |

The minimal protocol is not sufficient for millimetre TCP. Standard is the
minimum bounded-study candidate; high-confidence is for held-out validation.
Position-only and orientation-only are not complete.

## 8. Uncertainty vs error

- **Estimated parameter uncertainty**: covariance from the synthetic fit.
- **Actual synthetic calibration error**: difference from injected truth.
- **TCP prediction error**: held-out residual after applying the candidate.
- These are different quantities. A small covariance does not prove a small
  physical error; a small fit residual does not prove calibration.

## 9. Failure cases

- Fixed-pose base/TCP gauge: retained as FAIL/BLOCKED example.
- Poor excitation: rank 6; solver does not claim 9 parameters.
- Linear loss with outliers: bias.
- Position-only/orientation-only: rank deficient.
- Covariance unavailable when rank < parameter count.

## 10. Verdict

`SYNTHETIC CALIBRATION SOLVER = VALIDATED FOR IDENTIFIABLE CASES`.
`PHYSICAL CALIBRATION = NO`.
`TCP/zero-offset physical values = NOT VERIFIED`.
