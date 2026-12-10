# UAV Gimbal Stabilization and Moving-Target Tracking

MATLAB/Simulink project for modeling and controlling a two-axis gimbal mounted on a moving Unmanned Aerial Vehicle (UAV).

The model computes the line of sight (LOS) from a moving UAV to a moving ground target, transforms the target direction into the UAV body frame, and controls the gimbal azimuth and elevation to maintain target tracking despite UAV attitude motion, sensor noise, actuator dynamics, and attitude disturbances.

<!-- CHANGED!!!! -->

The model also implements Kalman filtering for LOS angle and angular-rate estimation, as well as model-based sensor fusion combining encoder and gyroscope measurements to estimate the actual gimbal orientation, angular velocity, and gyroscope bias.

---

## Overview

The simulation includes:

- Moving UAV and ground-target trajectories
- Time-varying UAV roll, pitch, and yaw
- World-to-body coordinate transformation
- LOS azimuth and elevation calculation
- Angular measurement noise
<!-- CHANGED!!!! -->
- Kalman filtering for LOS angle and angular-rate estimation
- Encoder and gyroscope sensor modeling
- Model-based sensor fusion and gyroscope bias estimation
<!-- CHANGED!!!! -->
- Independent azimuth and elevation PID controllers
- Two-axis rotational gimbal dynamics
- Torque, angular-rate, and angular-position constraints
- Tracking-error monitoring
- 3D visualization of the simulated system

---

## Simulink Model

<!-- CHANGED!!!! -->

The simulation can be divided conceptually into six stages:

1. **UAV and target kinematics**
2. **LOS geometry and sensor model**
3. **LOS Kalman filtering**
4. **Gimbal control and dynamics**
5. **Encoder and gyroscope sensor fusion**
6. **Gimbal monitoring**

![Simulink model](media/model_overview.png)

### UAV and target kinematics

The UAV and target positions are generated as functions of time.

The relative target position in world coordinates is

$$
\mathbf{r}_W = \mathbf{p}_T - \mathbf{p}_U
$$

where $\mathbf{p}_U$ and $\mathbf{p}_T$ are the UAV and target positions, respectively.

The UAV attitude is represented by roll $\phi$, pitch $\theta$, and yaw $\psi$.

### World-to-body transformation

The relative target vector is transformed from world coordinates into the UAV body frame using

$$
\mathbf{r}_B = R^T \mathbf{r}_W
$$

with the body-to-world rotation matrix

$$
R = R_z(\psi)R_y(\theta)R_x(\phi)
$$

The body coordinate convention used in the model is:

- +x: forward
- +y: left
- +z: upward

Zero gimbal azimuth and elevation therefore correspond to a camera boresight aligned with the UAV +x body axis.

---

### Line-of-sight angles

The desired gimbal angles are calculated from the target vector expressed in body coordinates:

$$
\mathrm{az}_{\mathrm{des}} =
\mathrm{atan2}(y_B,x_B)
$$

and

$$
\mathrm{el}_{\mathrm{des}} =
\mathrm{atan2}\left(z_B,\sqrt{x_B^2+y_B^2}\right)
$$

<!-- CHANGED!!!! -->

Angular measurement noise is added to the desired LOS angles before they are supplied to the corresponding Kalman filters. The estimated LOS angles are subsequently supplied to the controller.

---

<!-- CHANGED!!!! -->

### Line-of-sight Kalman filtering

Independent discrete-time Kalman filters are implemented for the azimuth and elevation axes to estimate the desired LOS angles and their corresponding angular velocities from noisy angular measurements.

The filters are implemented explicitly using MATLAB Function blocks and operate with a sampling period of $T=0.01$ s, corresponding to a sampling frequency of 100 Hz.

**State-space model**

For each axis, the state vector is defined as

$$
\mathbf{x}_k =
\begin{pmatrix}
\theta_k \\
\omega_k
\end{pmatrix}
$$

where:

- $\theta_k$: LOS angle.
- $\omega_k$: LOS angular velocity.

Assuming approximately constant angular velocity between consecutive measurements, the discrete-time state evolution is described by

$$
\mathbf{x}_k =
\mathbf{F}\mathbf{x}_{k-1}+\mathbf{w}_k
$$

with the state transition matrix

$$
\mathbf{F} =
\begin{pmatrix}
1 & T \\
0 & 1
\end{pmatrix}
$$

and process noise

$$
\mathbf{w}_k \sim \mathcal{N}(\mathbf{0},\mathbf{Q})
$$

The measurement model is given by

$$
z_k = \mathbf{H}\mathbf{x}_k+v_k
$$

where

$$
\mathbf{H} =
\begin{pmatrix}
1 & 0
\end{pmatrix}
$$

and

$$
v_k \sim \mathcal{N}(0,R)
$$

Although only the LOS angle is directly measured, the angular velocity can be estimated from the temporal evolution of the angular measurements.

**Process and measurement noise**

Deviations from the constant-angular-velocity assumption are modeled through continuous-time white angular acceleration noise. The corresponding discrete process noise covariance matrix is

$$
\mathbf{Q} =
q
\begin{pmatrix}
T^3/3 & T^2/2 \\
T^2/2 & T
\end{pmatrix}
$$

where $q$ is the spectral density of the angular acceleration noise.

The measurement noise covariance is given by

$$
R = \sigma_z^2
$$

where $\sigma_z$ is the assumed standard deviation of the angular measurement noise.

**Kalman filter prediction and update**

At each time step, the state vector and its associated covariance matrix are predicted according to

$$
\hat{\mathbf{x}}_{k|k-1}
=
\mathbf{F}\hat{\mathbf{x}}_{k-1|k-1}
$$

$$
\mathbf{P}_{k|k-1}
=
\mathbf{F}\mathbf{P}_{k-1|k-1}\mathbf{F}^T
+\mathbf{Q}
$$

The innovation, representing the difference between the measured and predicted observations, is calculated as

$$
\mathbf{e}_k =
\mathbf{z}_k-\mathbf{H}\hat{\mathbf{x}}_{k|k-1}
$$

The Kalman gain is then calculated according to

$$
\mathbf{K}_k =
\mathbf{P}_{k|k-1}\mathbf{H}^T
\left(
\mathbf{H}\mathbf{P}_{k|k-1}\mathbf{H}^T
+\mathbf{R}
\right)^{-1}
$$

where $\mathbf{R}$ denotes the measurement noise covariance, which is a scalar for the LOS Kalman filters.

The predicted state is corrected using the innovation:

$$
\hat{\mathbf{x}}_{k|k}
=
\hat{\mathbf{x}}_{k|k-1}
+\mathbf{K}_k\mathbf{e}_k
$$

The state covariance matrix is updated using the Joseph formulation:

$$
\begin{aligned}
\mathbf{P}_{k|k} = {}&
(\mathbf{I}-\mathbf{K}_k\mathbf{H})
\mathbf{P}_{k|k-1}
(\mathbf{I}-\mathbf{K}_k\mathbf{H})^T \\
&+\mathbf{K}_k\mathbf{R}\mathbf{K}_k^T
\end{aligned}
$$

This formulation improves numerical robustness and helps preserve the positive semidefinite property of the covariance matrix.

**Angular wrapping**

For the azimuth axis, the innovation and estimated output angle are wrapped into the interval $[-\pi,\pi]$ using

$$
\alpha_{\mathrm{wrapped}} =
\mathrm{atan2}(\sin\alpha,\cos\alpha)
$$

This prevents discontinuities at the angular boundary from producing artificially large corrections in the Kalman filter.

The internal state maintains an unwrapped angular trajectory.

The estimated LOS angles are supplied to the PID controllers, while the estimated angular velocities are exported for subsequent analysis.

---

### Gimbal controller

<!-- CHANGED!!!! -->

Independent PID controllers are used for the azimuth and elevation axes. Each controller computes the commanded torque from the angular tracking error $e(t)$ between the estimated desired line-of-sight (LOS) direction and the estimated actual gimbal orientation. The former is obtained from the LOS Kalman filters, while the latter is obtained through encoder and gyroscope sensor fusion.

The ideal PID control law is given by

$$
\tau_{\mathrm{cmd}}(t) = K_p e(t) + K_i \int_0^t e(t')\,dt' + K_d \frac{de(t)}{dt}
$$

where:

- $K_p$: proportional gain, which determines the response to the instantaneous tracking error.
- $K_i$: integral gain, which compensates for persistent tracking errors by accumulating the error over time.
- $K_d$: derivative gain, which accounts for the rate of change of the tracking error, providing damping and reducing overshoot.

**Derivative filtering**

Since differentiation amplifies high-frequency measurement noise, a first-order low-pass filter is applied to the derivative term. The filter coefficient $N$ determines the degree of high-frequency noise attenuation and the responsiveness of the derivative term. Smaller values of $N$ provide stronger noise attenuation but a slower derivative response, whereas larger values provide a faster response at the expense of increased noise sensitivity.

**Controller parameters**

| Axis | Kp | Ki | Kd | N |
|---|---:|---:|---:|---:|
| Azimuth | 2.0 | 0.5 | 0.20 | 100 |
| Elevation | 1.8 | 0.4 | 0.18 | 100 |

**Back-calculation anti-windup**

Back-calculation anti-windup is enabled with `Kb = 1` to prevent excessive accumulation of the integral term during actuator saturation.

Assuming zero initial integral contribution,

$$
I(t) = K_i \int_0^t e(t')\,dt'
$$

and therefore

$$
\frac{dI(t)}{dt} = K_i e(t)
$$

When the commanded torque exceeds the physical actuator limits, the integral term can continue accumulating error without producing additional actuator torque. This can cause overshoot and affect controller recovery.

To mitigate this effect, back-calculation modifies the evolution of the integral contribution according to

$$
\frac{dI(t)}{dt} = K_i e(t) + K_b \left(\tau_{\mathrm{sat}}(t) - \tau_{\mathrm{cmd}}(t)\right)
$$

where:

- $\tau_{\mathrm{cmd}}$: torque requested by the PID controller before saturation.
- $\tau_{\mathrm{sat}}$: torque after applying the physical actuator limits.
- $K_b$: back-calculation gain, which determines the strength of the correction.

The difference between the saturated and commanded torques provides a feedback correction, effectively reducing overshoot.

---

### Gimbal dynamics

Each gimbal axis is modeled using the rotational equation

$$
J\ddot{\theta} + b\dot{\theta} = \tau
$$

where:

- $J$ is the rotational inertia
- $b$ is the damping coefficient
- $\theta$ is the gimbal angle
- $\tau$ is the applied torque

The current model parameters are:

| Parameter | Azimuth | Elevation |
|---|---:|---:|
| Inertia J | 0.035 | 0.025 |
| Damping b | 0.06 | 0.05 |
| Maximum torque | ±1.5 N m | ±1.5 N m |
| Maximum angular rate | ±120 deg/s | ±120 deg/s |
| Angular range | Continuous | -90 to +30 deg |

---

<!-- CHANGED!!!! -->

### Encoder and gyroscope sensor fusion

Independent model-based Kalman filters are implemented for the azimuth and elevation axes to estimate the actual mechanical state of the gimbal by combining simulated encoder and gyroscope measurements with the rotational dynamics of the system.

Rather than directly supplying the true simulated gimbal orientation to the controller, the angular position and angular velocity are sampled and used to generate noisy sensor measurements.

**Sensor model**

The encoder measures the angular position according to

$$
z_{\mathrm{enc},k} =
\theta_k+v_{\mathrm{enc},k}
$$

The gyroscope measures the angular velocity according to

$$
z_{\mathrm{gyro},k} =
\omega_k+b_{\mathrm{gyro},k}
+v_{\mathrm{gyro},k}
$$

where:

- $v_{\mathrm{enc},k}$: encoder measurement noise.
- $v_{\mathrm{gyro},k}$: gyroscope measurement noise.
- $b_{\mathrm{gyro},k}$: time-varying gyroscope bias.

The gyroscope bias is modeled as a random walk:

$$
b_{\mathrm{gyro},k} =
b_{\mathrm{gyro},k-1}+\eta_k
$$

with

$$
\eta_k \sim
\mathcal{N}(0,q_bT)
$$

where $q_b$ is the spectral density of the gyroscope bias random walk.

**State-space model**

For each axis, the state vector is defined as

$$
\mathbf{x}_k =
\begin{pmatrix}
\theta_k \\
\omega_k \\
b_{\mathrm{gyro},k}
\end{pmatrix}
$$

Unlike the LOS Kalman filters, which assume approximately constant angular velocity, the sensor fusion filters incorporate the physical rotational dynamics of the gimbal.

The rotational equation can be expressed as a system of first-order differential equations:

$$
\frac{d\theta}{dt}=\omega
$$

$$
\frac{d\omega}{dt}
=
-\frac{b}{J}\omega+\frac{\tau}{J}
$$

The corresponding continuous-time state-space model is

$$
\dot{\mathbf{x}} =
\mathbf{A}_c\mathbf{x}
+\mathbf{B}_c\tau
+\mathbf{w}_c
$$

where

$$
\mathbf{A}_c =
\begin{pmatrix}
0 & 1 & 0 \\
0 & -b/J & 0 \\
0 & 0 & 0
\end{pmatrix}
$$

and

$$
\mathbf{B}_c =
\begin{pmatrix}
0 \\
1/J \\
0
\end{pmatrix}
$$

The gyroscope bias is assumed to remain constant in the deterministic part of the prediction, while its stochastic evolution is accounted for through the process noise covariance.

**Discretization of the rotational dynamics**

The deterministic continuous-time state-space model is discretized using a zero-order-hold assumption:

$$
\mathbf{x}_k =
\mathbf{F}\mathbf{x}_{k-1}
+\mathbf{B}\tau_{k-1}
+\mathbf{w}_k
$$

where

$$
\mathbf{F} = e^{\mathbf{A}_cT}
$$

and

$$
\mathbf{B} =
\int_0^T e^{\mathbf{A}_cs}\mathbf{B}_c\,ds
$$

Defining

$$
a=\frac{b}{J},
\qquad
d=e^{-aT},
\qquad
h=\frac{1-d}{a}
$$

the discrete state transition and control input matrices are given by

$$
\mathbf{F} =
\begin{pmatrix}
1 & h & 0 \\
0 & d & 0 \\
0 & 0 & 1
\end{pmatrix}
$$

and

$$
\mathbf{B} =
\begin{pmatrix}
(T-h)/b \\
(1-d)/b \\
0
\end{pmatrix}
$$

The previous sampled torque is used as the control input for the prediction step, avoiding a direct algebraic feedback loop between the estimator and the PID controller.

**Measurement model**

The measurement vector contains both encoder and gyroscope observations:

$$
\mathbf{z}_k =
\begin{pmatrix}
z_{\mathrm{enc},k} \\
z_{\mathrm{gyro},k}
\end{pmatrix}
$$

The measurement model is given by

$$
\mathbf{z}_k =
\mathbf{H}\mathbf{x}_k+\mathbf{v}_k
$$

with

$$
\mathbf{H} =
\begin{pmatrix}
1 & 0 & 0 \\
0 & 1 & 1
\end{pmatrix}
$$

Assuming independent encoder and gyroscope measurement errors, the measurement noise covariance matrix is

$$
\mathbf{R} =
\begin{pmatrix}
\sigma_{\mathrm{enc}}^2 & 0 \\
0 & \sigma_{\mathrm{gyro}}^2
\end{pmatrix}
$$

**Process noise covariance**

The implemented process noise covariance matrix accounts for uncertainty in the rotational dynamics and the stochastic evolution of the gyroscope bias:

$$
\mathbf{Q} =
\begin{pmatrix}
qT^3/3 & qT^2/2 & 0 \\
qT^2/2 & qT & 0 \\
0 & 0 & q_bT
\end{pmatrix}
$$

The angular position and velocity components use a white-angular-acceleration approximation, while the gyroscope bias is modeled independently as a random walk.

**Kalman filter prediction and update**

The sensor fusion filters follow the same recursive prediction and measurement update procedure described for the LOS Kalman filters, with the additional torque-dependent contribution to the state prediction:

$$
\hat{\mathbf{x}}_{k|k-1}
=
\mathbf{F}\hat{\mathbf{x}}_{k-1|k-1}
+\mathbf{B}\tau_{k-1}
$$

The filters combine information from the physical model and both sensors according to their respective uncertainties, allowing the actual angular position, angular velocity, and gyroscope bias to be estimated simultaneously.

The estimated angular positions are supplied to the corresponding PID controllers as feedback signals, while the estimated angular velocities and gyroscope biases are exported for subsequent analysis.

**Sensor and estimator parameters**

| Parameter | Value |
|---|---:|
| Sampling period | 0.01 s |
| Sampling frequency | 100 Hz |
| Assumed LOS measurement noise standard deviation | 0.05 deg |
| Encoder noise standard deviation | 0.02 deg |
| Gyroscope noise standard deviation | 0.1 deg/s |
| Initial simulated gyroscope bias | 0.3 deg/s |
| Gyroscope bias random-walk amplitude | 0.01 (deg/s)/√s |
| LOS process noise intensity $\sqrt{q}$ | 20 deg/s³⁄² |
| Sensor fusion process noise intensity $\sqrt{q}$ | 10 deg/s³⁄² |

The sensor characteristics and process noise intensities are configurable simulation parameters rather than specifications of particular commercial sensors.

---

## Disturbances and sensor noise

The UAV trajectory contains time-varying position and attitude components, requiring the gimbal to continuously adapt its orientation to maintain the target within the camera line of sight.

Additional attitude disturbances are introduced during the simulation to examine the transient response of the tracking controller.

Angular measurement noise is also included in the LOS measurements.

<!-- CHANGED!!!! -->

Furthermore, independent Gaussian measurement noise is introduced into the simulated encoder and gyroscope measurements. A time-varying gyroscope bias is also included to evaluate the capability of the sensor fusion algorithm to estimate systematic sensor errors.

Together, these effects provide a simple test environment for evaluating the tracking response under changing operating conditions.

---

## 3D Visualization

A MATLAB script reconstructs the simulation using data exported from Simulink and generates a 3D visualization of the tracking problem.

The visualization displays:

- UAV position and attitude
- Moving ground target
- Recent UAV and target trajectories
- UAV body coordinate axes
- True target LOS
- Actual camera boresight
- Camera field-of-view cone
- Gimbal azimuth and elevation
- Control torques
- True 3D pointing error

The true 3D pointing error is calculated from the angle between the LOS unit vector and camera boresight:

$$
\epsilon =
\cos^{-1}\left(
\mathbf{u}_{\mathrm{LOS}} \cdot
\mathbf{u}_{\mathrm{cam}}
\right)
$$

The field-of-view cone is intended as a visualization aid and it does not correspond to a model.

---

## Repository structure

```text
uav-gimbal-tracking-simulink/
│
├── README.md
├── LICENSE
│
├── model/
│   └── UAV_Gimbal_Stabilization_and_Moving_Target_Tracking.slx
│
├── animation_script/
│   ├── animate_gimbal_tracking.m
│
├── media/
│   ├── uav_gimbal_tracking.gif
│   ├── model_overview.png
```

---

## Running the project

1. Clone or download the repository.

2. Open the Simulink model:

   `model/UAV_Gimbal_Stabilization_and_Moving_Target_Tracking.slx`

3. Run the Simulink simulation.

4. Run:

   `scripts/animate_gimbal_tracking.m`

   to generate the 3D visualization and animated GIF.

---

## Results

Simulation results can be explored directly in Simulink through the diagnostic scopes included in the **Monitoring** subsystem. These scopes allow the desired and actual azimuth and elevation angles, as well as the corresponding tracking errors, to be inspected throughout the simulation.

<!-- CHANGED!!!! -->

Additional simulation data are exported to the MATLAB workspace to enable the evaluation of the implemented Kalman filters and sensor fusion algorithms.

The exported data allow the following quantities to be compared:

- True, measured, and estimated LOS angles.
- Estimated LOS angular velocities.
- True, measured, and estimated gimbal angular positions.
- True, measured, and estimated gimbal angular velocities.
- Simulated and estimated gyroscope biases.

These quantities can be used to investigate the performance of the state estimation algorithms, including measurement noise attenuation, angular estimation accuracy, gyroscope bias convergence, and the influence of process and measurement noise covariance parameters on the estimation performance.

![uav_gimbal_tracking](media/uav_gimbal_tracking.gif)

---

## Author

**Santiago Hernández Díaz**

PhD candidate in Physics

