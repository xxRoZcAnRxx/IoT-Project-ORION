# ORION — Simulation and Sensor-Fusion Validation Report

**Project:** ORION — Intelligent Rocket Flight Computer  
**Validation type:** Synthetic simulation and Monte Carlo testing  
**Status:** Experimental validation completed; physical hardware validation pending

---

## 1. Objective

The purpose of this validation campaign was to evaluate the behavior of ORION's simplified vertical-state estimator under simulated sensor noise, accelerometer bias, and barometric pressure drift.

The principal objectives were:

- Validate the pressure-to-relative-altitude conversion.
- Evaluate stationary accelerometer and barometer calibration.
- Compare pressure-only altitude measurements against Kalman-filter estimates.
- Evaluate sensitivity to pressure noise.
- Evaluate sensitivity to pressure drift.
- Compare three-state and four-state Kalman-filter configurations.

All results in this report are generated from synthetic sensor measurements. They do not represent measured BMP280 or MPU6050 performance.

## 2. Simulation architecture

### 2.1 Simplified trajectory

The simulation uses a one-dimensional vertical model:

\[
\frac{dh}{dt}=v
\]

\[
\frac{dv}{dt}=f_z-g
\]

Where:

- \(h\): altitude in metres.
- \(v\): vertical velocity in metres per second.
- \(f_z\): vertical specific force in metres per second squared.
- \(g=9.81\ \mathrm{m/s^2}\): gravitational acceleration.

Simulation parameters:

| Parameter | Value |
|---|---:|
| Sampling interval | 0.01 s |
| Sampling frequency | 100 Hz |
| Simulation duration | 10 s |
| Calibration duration | 10 s |
| Gravity | 9.81 m/s² |

The trajectory uses a prescribed acceleration profile. It is an artificial test input, not a prediction of actual rocket performance.

### 2.2 Synthetic accelerometer

The simulated accelerometer measurement is:

\[
a_m=f_z+b_a+w_a
\]

Where:

- \(b_a=0.15\ \mathrm{m/s^2}\): simulated constant bias.
- \(w_a\): zero-mean Gaussian noise.
- Noise standard deviation: \(0.10\ \mathrm{m/s^2}\).

Accelerometer bias is estimated using stationary calibration.

### 2.3 Synthetic barometer

Atmospheric pressure is generated using the standard-atmosphere approximation:

\[
P=P_0\left(1-\frac{h}{44330}\right)^{1/0.190294957}
\]

Relative altitude is recovered using:

\[
\Delta h=44330\left[1-\left(\frac{P}{P_{\mathrm{ref}}}\right)^{0.190294957}\right]
\]

The reference pressure is estimated from stationary calibration measurements.

The pressure-noise standard deviation used in the baseline experiments is 5 Pa. This is an illustrative simulation parameter, not a measured specification of the BMP280.

## 3. Pressure conversion validation

The pressure model was tested using known synthetic altitude values.

| True altitude | Generated pressure | Recovered altitude |
|---:|---:|---:|
| 0 m | 101325.00 Pa | 0 m |
| 10 m | 101204.94 Pa | 10 m |
| 50 m | 100725.87 Pa | 50 m |
| 100 m | 100129.62 Pa | 100 m |
| 500 m | 95461.69 Pa | 500 m |
| 1000 m | 89876.18 Pa | 1000 m |

Maximum inverse conversion error: approximately 0 m at the displayed numerical precision.

This validates the mathematical consistency of the forward and inverse implementations. It does not establish atmospheric accuracy under changing temperature or weather conditions.

## 4. Pressure-only altitude test

Simulation conditions:

- Pressure noise standard deviation: 5 Pa.
- Stationary reference-pressure calibration.
- Synthetic altitude generated using the same standard-atmosphere model.

Results:

| Metric | Result |
|---|---:|
| Pressure-only altitude RMSE | 0.4310 m |
| Mean altitude error | 0.0113 m |
| Altitude error standard deviation | 0.4308 m |

The pressure-only estimate provides a useful altitude measurement but is affected by pressure noise.

## 5. Three-state Kalman filter

The selected three-state estimator uses:

\[
x=
\begin{bmatrix}
h\\v\\b_a
\end{bmatrix}
\]

Where:

- \(h\): estimated altitude.
- \(v\): estimated vertical velocity.
- \(b_a\): residual accelerometer bias.

The pressure-derived altitude is used as the measurement.

The estimator combines inertial propagation with barometric altitude corrections.

### 5.1 Baseline Monte Carlo validation

Ten trials were performed using seeds 101–110.

| Metric | Mean | Standard deviation |
|---|---:|---:|
| Pressure-only altitude RMSE | 0.4226 m | 0.0037 m |
| Kalman altitude RMSE | 0.0658 m | 0.0111 m |
| Kalman velocity RMSE | 0.1199 m/s | 0.0283 m/s |

Additional observations:

- Kalman altitude RMSE was lower in all 10 trials.
- Mean altitude RMSE improvement: 84.44%.
- Maximum Kalman altitude RMSE: 0.0914 m.
- All reported RMSE values were finite.

These results demonstrate repeatable sensor fusion performance under the assumptions of the synthetic model.

## 6. Pressure-noise sensitivity

Ten trials were conducted at each pressure-noise level.

| Pressure noise | Pressure-only RMSE | Kalman altitude RMSE | Kalman velocity RMSE | Altitude improvement |
|---:|---:|---:|---:|---:|
| 2.5 Pa | 0.2113 m | 0.0355 m | 0.0906 m/s | 83.21% |
| 5 Pa | 0.4226 m | 0.0658 m | 0.1199 m/s | 84.44% |
| 10 Pa | 0.8452 m | 0.1250 m | 0.1614 m/s | 85.22% |
| 20 Pa | 1.6903 m | 0.2392 m | 0.2293 m/s | 85.86% |

### Interpretation

Increasing pressure noise increases both pressure-only and Kalman altitude errors.

The three-state estimator consistently reduces altitude error in these experiments.

However, this test uses independent white Gaussian pressure noise. It does not represent every real barometric disturbance.

## 7. Pressure-drift sensitivity

Pressure drift was simulated as a linear increase from zero to a specified maximum over the 10-second simulation.

Ten trials were conducted at each drift level.

| Maximum pressure drift | Pressure-only RMSE | Three-state Kalman RMSE | Velocity RMSE | Altitude improvement |
|---:|---:|---:|---:|---:|
| 0 Pa | 0.4226 m | 0.0680 m | 0.1271 m/s | 83.93% |
| 5 Pa | 0.4853 m | 0.2468 m | 0.1304 m/s | 49.18% |
| 10 Pa | 0.6395 m | 0.4838 m | 0.1460 m/s | 24.37% |
| 20 Pa | 1.0516 m | 0.9647 m | 0.2005 m/s | 8.27% |

### Interpretation

Pressure drift substantially degrades the altitude estimate.

At 20 Pa maximum drift, the three-state filter provides only a small improvement over pressure-only altitude.

This reveals an important limitation: the selected estimator compensates for accelerometer bias but does not explicitly estimate barometric pressure drift.

## 8. Three-state versus four-state comparison

An experimental four-state filter was implemented with:

\[
x=
\begin{bmatrix}
h\\v\\b_a\\b_p
\end{bmatrix}
\]

The additional state \(b_p\) represents pressure bias expressed in equivalent altitude metres.

The pressure measurement model is:

\[
z=h+b_p+\nu
\]

### 8.1 Initial comparison

With the original initialization, the four-state filter produced:

| Maximum pressure drift | Three-state RMSE | Four-state RMSE |
|---:|---:|---:|
| 0 Pa | 0.0680 m | 0.2174 m |
| 5 Pa | 0.2468 m | 0.3335 m |
| 10 Pa | 0.4838 m | 0.5451 m |
| 20 Pa | 0.9647 m | 1.0017 m |

The four-state estimator performed worse in altitude RMSE at all tested drift levels.

### 8.2 Known-ground initialization experiment

The four-state filter was then initialized using a known stationary ground altitude:

\[
h(0)=0,\quad v(0)=0,\quad b_a(0)=0,\quad b_p(0)=0
\]

The initial altitude covariance was reduced to reflect the assumed known ground reference.

Results:

| Maximum pressure drift | Three-state RMSE | Four-state RMSE |
|---:|---:|---:|
| 0 Pa | 0.0680 m | 0.1216 m |
| 5 Pa | 0.2468 m | 0.2427 m |
| 10 Pa | 0.4838 m | 0.4605 m |
| 20 Pa | 0.9647 m | 0.9200 m |

The four-state filter improved substantially compared with its original initialization.

However, its pressure-bias diagnostic showed:

| Diagnostic | Result |
|---|---:|
| True final equivalent altitude bias | -1.6686 m |
| Estimated final pressure bias | -0.0148 m |
| Pressure-bias estimation RMSE | 0.9559 m |

The filter did not successfully track the injected pressure drift.

### 8.3 Observability limitation

The measurement equation contains the sum of altitude and pressure bias:

\[
z=h+b_p+\nu
\]

A constant change in altitude can be offset by an opposite change in pressure bias without changing the measurement.

The four-state system therefore has an unobservable constant-offset state combination under its current linear model.

The known initial ground condition supplies an initial constraint, but does not demonstrate reliable independent pressure-bias estimation throughout the trajectory.

### 8.4 Decision

The four-state estimator remains experimental.

The three-state filter is retained as the main ORION simulation baseline because it is simpler and provides better altitude performance in the zero-drift condition.

The four-state filter should not be described as a validated pressure-drift compensation solution.

## 9. Main conclusions

The simulation campaign supports the following findings:

1. The pressure-to-relative-altitude conversion is mathematically consistent.
2. Stationary calibration can estimate the simulated constant accelerometer bias.
3. The three-state Kalman filter reduces altitude error under simulated white pressure noise.
4. Increasing pressure noise increases estimation error.
5. Pressure drift is a significant limitation of the current estimator.
6. The tested four-state pressure-bias estimator does not reliably recover the injected drift.
7. A known initial ground reference improves four-state altitude estimation but does not resolve all observability limitations.

## 10. Limitations and assumptions

The following limitations must accompany any presentation of these results:

- All sensor measurements are synthetic.
- Pressure noise is modeled as independent Gaussian noise.
- Pressure drift is modeled as a linear ramp.
- The standard-atmosphere model is used for both pressure generation and conversion.
- Accelerometer scale-factor error is not included.
- Sensor-axis misalignment is not included.
- Temperature-dependent sensor drift is not included.
- Vibration and high-dynamic effects are not modeled.
- Attitude and three-dimensional motion are not modeled.
- The simulation uses a prescribed vertical acceleration profile.
- The calibration and filter assumptions are idealized relative to physical hardware.

Consequently, these results do not establish flight readiness, hardware accuracy, or certification.

## 11. Selected estimator

**Current selected baseline: three-state Kalman filter.**

The four-state estimator remains an experimental comparison.

Future physical validation should characterize the actual sensor noise, calibration repeatability, pressure drift, sampling behavior, and timing on the ESP32 prototype.

## 12. Validation status

| Component | Status |
|---|---|
| Synthetic vertical trajectory | Completed |
| Synthetic accelerometer model | Completed |
| Synthetic pressure model | Completed |
| Pressure-altitude conversion test | Completed |
| Stationary calibration simulation | Completed |
| Three-state Kalman implementation | Completed |
| Baseline Monte Carlo validation | Completed |
| Pressure-noise sensitivity | Completed |
| Pressure-drift sensitivity | Completed |
| Four-state comparison | Completed |
| Physical sensor characterization | Pending |
| ESP32 integrated estimator validation | Pending |

---

**Final assessment:** ORION has a reproducible simulation-based sensor-fusion baseline. The three-state Kalman filter is the selected estimator for the current prototype, subject to future physical sensor characterization and bench testing.
