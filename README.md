# GPS/Magnetometer-Aided INS for a UAV with Gyroscope Bias Estimation

This project simulates a strapdown **Inertial Navigation System (INS)** for a UAV mission and
corrects it with an **error-state (indirect) Extended Kalman Filter**. The filter fuses four
aiding sources: GPS position, GPS velocity, a magnetometer and a gravity-vector measurement.
It also estimates the **gyroscope bias** online.

It was developed for the *Sistemi di Guida e Navigazione* (Guidance and Navigation Systems)
course. Author: Emanuele Rossi.

- **Simulation environment:** MATLAB / Simulink, model `navigation_filter.slx`, saved with R2025b.
- **Navigation frame:** NED.
- **Position:** geodetic latitude, longitude and height (WGS-84).
- **Attitude:** 3-2-1 (ZYX) Euler angles.
- **Body frame:** x forward, y right, z down.

---

## 1. Overview

```
 trajData.mat ──► Physics simulation ──► IMU (200 Hz) ─────┐
 (true trajectory)   │  true attitude,      gyro + noise + bias
                     │  velocity, LLH,      accel + noise     │
                     │  f_ib^b, ω_ib^b                        ▼
                     ├──► Magnetometer (50 Hz) ───────► ┌───────────────────────────┐
                     ├──► GPS pos/vel (5 Hz) ─────────► │ Navigation Filter         │
                     └──► gravity in body frame ──────► │  • gyro bias removal      │──► Θ_n, v_n, p_llh
                                                        │  • strapdown mechanization│
                                                        │  • 12-state error EKF     │
                                                        └───────────────────────────┘
                     IMU ──► "mechanization ideal" (open-loop INS, no EKF) ──► Θ_n_MEC, v_n_MEC, p_llh_MEC
```

The open-loop mechanization branch (**MEC**) runs at the same time as the filter. Comparing the
two shows how much the EKF improves on pure inertial dead-reckoning.

---

## 2. Repository layout

```
.
├── main.m                      # Entry point: parameters, sensor models, P0, buses, runs the simulation
├── plot_script.m               # Reads the logged signals, plots them and exports SVGs to risultati/
├── navigation_filter.slx       # Simulink model (R2025b)
├── trajData.mat                # Reference trajectory (200 s at 200 Hz), loaded by main.m
├── readme.txt                  # Original short notes (Italian)
├── simulink_functions/
│   ├── mechanization.m         # Strapdown mechanization (standalone copy of the block code)
│   ├── earth_rate_n.m          # Earth rotation rate ω_ie^n
│   └── transport_rate_n.m      # Transport rate ω_en^n
├── transformations/
│   ├── dcm_b_n_from_eul.m      # Body→NED DCM from 3-2-1 Euler angles
│   ├── dcm_n_b_from_eul.m      # NED→body DCM
│   └── eul_rpy_from_dcm_b_n.m  # Euler angles from a DCM (handles gimbal lock)
├── trajectory_generation/
│   ├── WP_gen.m                # Builds waypoints (3 selectable missions) in geodetic coordinates
│   ├── trajectory_generation_minimal_v3.m  # geoTrajectory → INS-ready trajData.mat
│   ├── trajectory_gen.m        # Older generator with consistency checks (velocity/position/quaternion)
│   ├── trasf_*.m               # Geodetic ↔ ECEF ↔ NED conversions (degrees, WGS-84 globals)
│   ├── navi2body.m, q_multi.m, conj_q.m    # Quaternion utilities
│   └── trajData.mat            # Same trajectory file as in the root folder
└── risultati/                  # 17 SVG figures exported by plot_script.m
```

---

## 3. Requirements

- **MATLAB R2025b** with **Simulink**.
- To regenerate the trajectory only:
  - **Navigation Toolbox** or **Sensor Fusion and Tracking Toolbox**, for `geoTrajectory`,
    `quaternion` and `quat2eul`;
  - **DSP System Toolbox** and **Signal Processing Toolbox**, for `fdesign.lowpass`, `design`
    and `filtfilt`.

---

## 4. How to run

> ⚠️ **Model name mismatch.** `main.m` loads the model as `model = 'UAV_INS';`, but the file in
> this folder is `navigation_filter.slx`. Before you run anything, do one of the following:
> - change that line in `main.m` to `model = 'navigation_filter';`, or
> - rename `navigation_filter.slx` to `UAV_INS.slx`.

```matlab
% from the project root folder
main
```

`main.m` does the following in order:

1. Adds `transformations/` and `simulink_functions/` to the MATLAB path.
2. Loads `trajData.mat` and sets the initial conditions from its first sample. The simulation
   lasts `t_f = trajData.t(end)` and must be shorter than 300 s.
3. Defines the WGS-84 Earth model, the sensor errors, the filter tuning and `P0`.
4. Builds the `timeseries` inputs and creates the Simulink bus objects with
   `Simulink.Bus.createObject`.
5. Runs `sim(model)` and then `plot_script`, which saves every figure as an SVG in
   `risultati/`.

To regenerate the trajectory, run these two scripts in order, inside `trajectory_generation/`:

```matlab
WP_gen                              % choose the mission with traj_sel = 1, 2 or 3
trajectory_generation_minimal_v3    % writes trajData.mat
```

Then copy the new `trajData.mat` to the root folder.

---

## 5. Simulink model (`navigation_filter.slx`)

| Block | Content |
|---|---|
| **Physics simulation** | Reads the true trajectory with `From Workspace` blocks (`ts_llh`, `ts_v_n`, `ts_eul`, `ts_omega_ib_b`, `ts_f_ib_b`). It computes the true magnetic field in the body frame, $B^b = C_n^b B^n$, and the true gravity in the body frame, $g^b = C_n^b [0,0,g]^\top$. |
| **IMU** | Zero-order hold at `1/f_IMU`. The accelerometer output is $\tilde f = f + n_a$. The gyroscope output is $\tilde\omega = \omega + n_g + b_g$, where $b_g$ is the constant `bias_gyro_true`. |
| **Magnetometer** | Zero-order hold at `1/f_mag`, plus white noise $\sigma_{mag}$. |
| **GPS** | Zero-order hold at `1/f_GPS`, plus white noise on LLH position (rad, rad, m) and on NED velocity. |
| **Navigation Filter** | 1. *Gyroscope with bias* subtracts the estimated bias from the gyro measurement.<br>2. *mechanization meas* runs the strapdown INS.<br>3. *EKF block* runs the 12-state error-state EKF.<br>The EKF corrections are fed back to the mechanization through `Unit Delay` blocks. Gains `flag_EKF` and `flag_sottrai` can disable the corrections and the bias subtraction. |
| **mechanization ideal** | Open-loop mechanization with zero corrections. A `Switch` controlled by `flag_mech_meas` selects its input: the measured IMU signals or the ideal (true) signals. |

**Logged to the workspace:** true, estimated and MEC values of `Theta_n`, `v_n` and `p_llh`;
the EKF outputs `delta_Theta`, `delta_v_n` and `delta_p`; `bias_gyro`; `omega_ib_b_detrend`;
and the covariance `Pk`.

---

## 6. Algorithms

### 6.1 Strapdown mechanization (NED, forward Euler at $T_{IMU}$)

$$
\omega_{nb}^b = \omega_{ib}^b - C_n^b\,(\omega_{ie}^n + \omega_{en}^n), \qquad
\dot\Theta = T(\Theta)\,\omega_{nb}^b
$$

$$
\dot v^n = C_b^n f^b + g^n - (2\omega_{ie}^n + \omega_{en}^n)\times v^n
$$

$$
\dot\varphi = \frac{v_N}{R_M + h}, \qquad
\dot\lambda = \frac{v_E}{(R_N + h)\cos\varphi}, \qquad
\dot h = -v_D
$$

- $R_M$ and $R_N$ are the WGS-84 meridian and prime-vertical radii of curvature.
- Gravity is taken as constant, $g = 9.80665\ \text{m/s}^2$. The Somigliana model is
  implemented but disabled.
- After each step, the EKF corrections are injected:
  - attitude: $C \leftarrow (I - [\delta\theta]_\times)\,C$;
  - velocity and position: $x \leftarrow x - \delta x$.

### 6.2 Error-state EKF (12 states)

$$
\delta x = \begin{bmatrix}\delta\theta & \delta v^n & \delta p_{llh} & \delta b_g\end{bmatrix}^\top,
\qquad \delta x := \text{nominal} - \text{true}
$$

**Continuous-time error model.** Only the non-zero blocks are listed:

$$
F_{\theta\theta} = -[\omega_{in}^n]_\times,\quad
F_{\theta b} = -C_b^n,\quad
F_{v\theta} = -[f^n]_\times,\quad
F_{vv} = -[2\omega_{ie}^n + \omega_{en}^n]_\times,\quad
F_{pv} = \mathrm{diag}\!\left(\tfrac{1}{R_M+h},\ \tfrac{1}{(R_N+h)\cos\varphi},\ -1\right)
$$

**Process noise.** The noise vector is $w = [n_g, n_a, n_{bg}]$, which means gyro white noise,
accelerometer white noise and a random walk on the gyro bias. Discretisation is first order:

$$
\Phi = I + F\,T_{IMU}, \qquad Q_d = G\,Q_c\,G^\top\,T_{IMU}
$$

**Measurement updates.** They run in sequence, each at its own rate:

| Measurement | Residual $r$ | $H$ | $R$ |
|---|---|---|---|
| Gravity in body frame | $C_n^b g^n - g^b_{meas}$ | $[C_n^b [g^n]_\times,\ 0,\ 0,\ 0]$ | $\sigma_a^2$ |
| Magnetometer (unit-normalised) | $\widehat{C_n^b m^n} - \widehat{m^b_{meas}}$ | $J_{norm}\,[C_n^b [m^n]_\times,\ 0,\ 0,\ 0]$ | $(\sigma_{mag}/\lVert B\rVert)^2$ |
| GPS position (LLH) | $p_{llh} - p_{GPS}$, with longitude wrapped | $[0,\ 0,\ I,\ 0]$ | $\sigma_{GPS,llh}^2$ |
| GPS velocity (NED) | $v^n - v_{GPS}$ | $[0,\ I,\ 0,\ 0]$ | $\sigma_{GPS,v}^2$ |

Each update uses the **Joseph form** of the covariance and then symmetrises $P$. The error-state
estimate is rebuilt at every IMU step: it starts from zero and accumulates the corrections of
the updates that run in that step. The gyro bias estimate is updated as
$\hat b_g \leftarrow \hat b_g - \delta\hat b_g$.

---

## 7. Main parameters (from `main.m`)

| Quantity | Value |
|---|---|
| Trajectory | 200 s at 200 Hz. Origin at 42° N, 10° E, 20 m. Starts at rest. Phases: climb, turn, cruise, descending turn, approach. |
| IMU, magnetometer, GPS rates | 200 Hz, 50 Hz, 5 Hz |
| Accelerometer noise $\sigma_a$ | 0.03 m/s²/√Hz |
| Gyroscope noise $\sigma_g$ | 0.02 °/s/√Hz |
| True gyroscope bias | [0.5, −0.3, 0.2] °/s |
| Gyro bias random walk | 2·10⁻⁴ (per axis) |
| Magnetometer noise | 0.5 µT. Reference field $B^n$ = [23.57, 1.54, 41.04] µT. |
| GPS position noise (1σ) | N 1.5 m, E 1.5 m, h 3 m, converted to rad, rad, m |
| GPS velocity noise (1σ) | [0.08, 0.08, 0.12] m/s |
| Initial covariance $P_0$ (1σ) | Attitude 5°. Velocity 1 m/s. Position 10 / 10 / 15 m. Gyro bias 0.1. |
| Random seed | `seed = 0` by default, so runs are reproducible. Set `answer = 'Y'` for a random seed. |

### Configuration flags (`main.m`)

| Flag | Effect |
|---|---|
| `flag_EKF` | Enables feedback of the EKF corrections to the mechanization |
| `flag_MAG`, `flag_GPS_pos`, `flag_GPS_vel` | Enable the individual aiding updates |
| `flag_sottrai` | Subtracts the estimated gyro bias from the gyro measurements |
| `flag_mech_meas` | MEC branch input: measured IMU signals (`true`) or ideal signals (`false`) |
| `par_NF.flag_MAG_normalize` | Uses the unit-normalised magnetometer vector |
| `par_NF.reset_EKF` | Resets `P` and the bias estimate at every step (debugging only) |

---

## 8. Results

`plot_script.m` produces the figures saved in [`risultati/`](risultati):

- attitude, velocity and position: true vs estimated, and estimation error. Position errors are
  shown in metres (N/E/h).
- the same comparison for the open-loop mechanization (MEC).
- the EKF error-state outputs.
- the gyro bias estimate vs the true value.
- the bias-corrected gyro rates.
- $\mathrm{tr}(P_k)$.
- the 3D trajectory.

| Attitude error (EKF) | Attitude error (open-loop INS) |
|---|---|
| ![](risultati/02_Theta_n_error_est_minus_true.svg) | ![](risultati/04_Theta_n_MEC_error_MEC_minus_true.svg) |
| **Position error (EKF)** | **Position error (open-loop INS)** |
| ![](risultati/10_p_NED_error_est_minus_true_meters.svg) | ![](risultati/12_p_llh_MEC_error_MEC_minus_true_meters.svg) |
| **Gyroscope bias estimate** | **Covariance trace** |
| ![](risultati/14_Accelerometer_bias_estimate_vs_true.svg) | ![](risultati/16_EKF_covariance_trace_Pk.svg) |

---

## 9. Notes and known quirks

- **Model name.** `main.m` refers to `UAV_INS`, but the model file is
  `navigation_filter.slx`. See [How to run](#4-how-to-run).
- **Gravity pseudo-measurement.** The gravity vector given to the EKF (`gb`) is computed from
  the *true* attitude and has no added noise. It is an idealised pseudo-measurement that makes
  roll and pitch observable. A real system would derive it from the accelerometer during
  low-dynamics phases.
- **Leftover names from the accelerometer-bias version.** Some labels and comments still refer
  to the earlier version that estimated the accelerometer bias:
  - the IMU constant block is named `acc bias`, but it holds `bias_gyro_true`;
  - in `plot_script.m`, the bias figure is titled "Accelerometer bias" and its y-axis is in
    m/s². The quantity plotted is the gyro bias, in rad/s;
  - the figure "f_ib_b detrended" actually plots `omega_ib_b_detrend`;
  - in `main.m`, the comments for `sigma_bg_rw` and `sig_bg0` use acceleration units.

  These are cosmetic only. The computations use the gyro bias.
- **Unused flags.** `flag_ideal_MAG` and `flag_ideal_GPS` are defined but not used.
- **Unused helpers.** The `.m` files in `simulink_functions/` (`mechanization.m`,
  `earth_rate_n.m`, `transport_rate_n.m`) are standalone versions. The model runs its own
  copies inside the MATLAB Function blocks, so editing these files does not change the
  simulation. The *mechanization ideal* block does call `dcm_b_n_from_eul` from
  `transformations/`, so that folder must be on the path.
- **Euler integration.** All propagation uses first-order Euler integration at 200 Hz.
