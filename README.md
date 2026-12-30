# Quadcopter Guidance, Navigation & Control
### Four-Target Interception with GPS/IMU Sensor Fusion

**Colorado State University — M.Eng Aerospace Engineering — MECH 580B6 Final Project — May 2026**

## Project Overview

This project designs a complete guidance, navigation, and control (GN&C) algorithm for a quadcopter that must intercept four moving targets in sequence inside a Simulink six-degree-of-freedom (6-DOF) plant model. The controller may use only GPS and IMU measurements: it estimates its own state, propagates each moving target, steers toward it, and commands the vehicle with a vertical force and three body-axis torques.

| Parameter | Value |
|---|---|
| Plant | Simulink 6-DOF quadcopter model (NED frame) |
| Sensors available | GPS (position, velocity) and IMU (acceleration, angular rate) |
| Controller | MATLAB Function block (`QC Controller`) |
| Command vector | u = [F_z, τ_φ, τ_θ, τ_ψ]ᵀ |
| Intercept criterion | Distance to target < 10 m |
| Requirement | All four intercepts in under 1,000 s |
| Result, ideal sensors | 4 of 4 intercepted in **157.01 s** |
| Result, noisy/biased sensors | 4 of 4 intercepted in **307.21 s** |
| Implementation | MATLAB / Simulink |

## Methodology

### 1. Navigation: GPS-aided inertial complementary filter

IMU acceleration is rotated from the body frame to NED using the estimated Euler angles, then used to predict velocity and position:

$$\hat{v}_{k|k-1} = \hat{v}_{k-1} + a_{NED}\,\Delta t, \qquad \hat{r}_{k|k-1} = \hat{r}_{k-1} + \hat{v}_{k|k-1}\,\Delta t$$

The prediction is corrected with GPS position and velocity:

$$\hat{r}_k = (1-w_r)\,\hat{r}_{k|k-1} + w_r\,r_{GPS}, \qquad \hat{v}_k = (1-w_v)\,\hat{v}_{k|k-1} + w_v\,v_{GPS}$$

| Case | w_r | w_v |
|---|---|---|
| Ideal sensors | 0.98 | 0.92 |
| Noisy/biased sensors | 0.995 | 0.970 |

Attitude is estimated by integrating bias-corrected gyro rates; desired yaw is held at ψ_d = 0.

### 2. Guidance: PD law on relative state with target switching

$$a_{cmd} = K_p\,(r_t - \hat{r}) + K_d\,(v_t - \hat{v})$$

Each target is propagated every step (r_{t,k+1} = r_{t,k} + v_t Δt). When ‖r_t − r̂‖ < 10 m the controller switches to the next target; after the fourth intercept it commands a final-position hold.

### 3. Control: outer and inner loops

- **Outer loop:** desired horizontal acceleration → desired roll and pitch by small-angle approximation (φ_d = a_y/g, θ_d = −a_x/g), saturated at 15° (ideal case) and 18° (noisy case).
- **Inner loop:** PD attitude control for roll, pitch and yaw torques.
- **Thrust:** F_z = m(a_z − g), where negative F_z is upward thrust in this plant convention.

## Results

**Ideal sensors**

| Target | Intercepted | Time (s) | Distance (m) |
|---|---|---|---|
| 1 | Yes | 40.10 | 9.8712 |
| 2 | Yes | 77.10 | 9.9606 |
| 3 | Yes | 115.28 | 9.9888 |
| 4 | Yes | 157.01 | 9.7955 |

**Noisy/biased sensors** (accelerometer, gyro, GPS position and GPS velocity bias and noise)

| Target | Intercepted | Time (s) | Distance (m) |
|---|---|---|---|
| 1 | Yes | 37.60 | 9.9771 |
| 2 | Yes | 66.10 | 9.8811 |
| 3 | Yes | 240.81 | 9.9446 |
| 4 | Yes | 307.21 | 9.9586 |

## Key Lessons

- **The first noisy run failed.** Gyro bias caused attitude drift and GPS noise caused position and velocity fluctuations. Compensating the known sensor biases and raising the GPS correction weights turned it into a full mission success.
- **Guidance is only as good as navigation.** With ideal sensors, direct GPS tracking was nearly enough; with noisy sensors, bias compensation and stronger fusion were essential.
- **Aggressive gains cause looping and overshoot.** Moderate proportional gains, stronger velocity damping, acceleration saturation and attitude command limits gave a simple, stable controller for both cases.

## Files

| File | Description |
|---|---|
| `quadcopter-gnc_report.pdf` | Full project report with trajectories, mission logs and equations |

## Tools

MATLAB · Simulink · Sensor fusion · State estimation · PD control · 6-DOF simulation
