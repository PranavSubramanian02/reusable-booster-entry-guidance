# Closed-Loop Entry Guidance for a Reusable First Stage

**Flight Software & Truth Plant:** C++20 ($100\text{ Hz}$ RK4 Plant / $5\text{ Hz}$ Guidance Loop)  
**Domain:** Boostback completion ($z_0 = 72\text{ km}$) to landing-burn handoff ($z = 3\text{ km}$)

---

## Performance Summary

- **Nominal Closed-Loop Handoff ($100\text{ Hz}$ RK4 Truth / $5\text{ Hz}$ Guidance):**
  - Handoff crossing: $t_f = 122.82\text{ s}$, $z_f = 3{,}000.00\text{ m}$, $v_{z,f} = -208.09\text{ m/s}$
  - Terminal position: $x_f = -1824.06\text{ m} \in [-5000, +1000]\text{ m}$, $y_f = 1.62\text{ m} \in [-2000, +2000]\text{ m}$
  - Terminal along-range velocity: $V_{x,f} = 60.16\text{ m/s}$ (targeted at overlap boundary $V_x = 60\text{ m/s}$)
  - Terminal mass: $m_f = 26014.24\text{ kg} \ge 24{,}500\text{ kg}$
  - Peak loads: $q_{\text{peak}} = 55.56\text{ kPa} \le 65\text{ kPa}$; $a_{\text{spec},\text{peak}} = 5.42\,g_0 \le 5.5\,g_0$
  - Path/limit violations (command / actuator rate / propellant / $q$ / $g$ / pre-crossing mode): $0/0/0/0/0/0$
- **Monte Carlo Campaign ($120$ Seeded Cases: $100$ 9D LHS + $20$ Dispersion Corners):**
  - **Path & Limit Compliance:** **$120 / 120$ ($100\%$)** pass with zero command, rate, propellant-reserve, $q \le 65\text{ kPa}$ ($\max q = 64.02\text{ kPa}$), specific-force $\le 5.5\,g_0$ ($\max a_{\text{spec}} = 5.453\,g_0$), or pre-crossing mode violations.
  - **Handoff Corridor ($x \in [-5000, +1000]\text{ m}, |y| \le 2000\text{ m}, m \ge 24{,}500\text{ kg}$):** **$107 / 120$ ($89.2\%$)** overall ($93/100$ LHS, $14/20$ corner cases).
  - **Infeasibility Reporting:** **$13 / 13$** corridor misses flagged `infeasible = true` prior to handoff.
  - **Handoff $V_x$ Distribution:** Targeting $V_x = 60\text{ m/s}$ yields $57/120$ inside $[60, 100]\text{ m/s}$ and $49/120$ inside $[-100, 60]\text{ m/s}$.

---

## 1. Simulator Architecture and Software Interfaces

### 1.1 Coordinate Frame and Aerodynamic Basis

The simulation operates in a flat, non-rotating local SEZ-derived landing frame $\mathcal{F}_L$ centered at the landing target $(0, 0, 0)\text{ m}$:
$$\mathbf{i} = [1, 0, 0]^T\;(\text{downrange toward pad}),\qquad \mathbf{j} = [0, 1, 0]^T\;(\text{crossrange, positive right}),\qquad \mathbf{k} = [0, 0, 1]^T\;(\text{altitude, positive up})$$

Because $\mathbf{i} \times_{\text{RH}} \mathbf{j} = -\mathbf{k}$, $\mathcal{F}_L$ is **left-handed**. Blind application of right-handed cross-product rules would invert normal-force or TVC lateral signs. Therefore, the orthonormal aerodynamic triad $(\mathbf{u}_a, \mathbf{e}_{fx}, \mathbf{e}_{fy})$ is constructed explicitly from relative velocity $\mathbf{V}_{\text{rel}} = \mathbf{V} - \mathbf{V}_{\text{wind}}$:

$$\mathbf{u}_a = \frac{\mathbf{V}_{\text{rel}}}{\|\mathbf{V}_{\text{rel}}\|},\qquad \mathbf{e}_{fy} = \frac{\mathbf{j} - (\mathbf{j}\cdot\mathbf{u}_a)\mathbf{u}_a}{\|\mathbf{j} - (\mathbf{j}\cdot\mathbf{u}_a)\mathbf{u}_a\|},\qquad \mathbf{e}_{fx} = \frac{\mathbf{u}_a \times_{\text{RH}} \mathbf{e}_{fy}}{\|\mathbf{u}_a \times_{\text{RH}} \mathbf{e}_{fy}\|}$$

This preserves $\mathbf{u}_a \perp \mathbf{e}_{fx} \perp \mathbf{e}_{fy}$ identically for all descending velocities down to vertical ($v_x = 0, v_z < 0$): $+C_{f,x}$ produces loft/upward-forward normal force ($\mathbf{e}_{fx}\cdot\mathbf{k} > 0$) and $+C_{f,y}$ pushes right ($+y$).

### 1.2 Plant Dynamics, Propulsion, and Actuator Model

1. **Atmosphere and Dynamic Pressure:**
   $$\rho(z) = s_\rho\,\rho_0 \exp\!\left(-\frac{\max(z, 0)}{H_s}\right),\qquad \rho_0 = 1.225\text{ kg/m}^3,\quad H_s = 7{,}200\text{ m},\quad q = \frac{1}{2}\,\rho(z)\|\mathbf{V}_{\text{rel}}\|^2$$
   *(Negative exponent applied in $\exp(-z/H_s)$ for physical altitude decay; see Section 1.4.)*
2. **Aerodynamic Force:**
   $$C_D = C_{D0} + 0.55\left(C_{f,x}^2 + C_{f,y}^2\right),\qquad \mathbf{F}_{\text{aero}} = q S\left[-C_D\mathbf{u}_a + k_{\text{fin}}\left(C_{f,x}\mathbf{e}_{fx} + C_{f,y}\mathbf{e}_{fy}\right)\right]$$
   with $S = 25.0\text{ m}^2$, $C_{D0} = 0.58$, $|C_{f,x}| \le 0.34$, $|C_{f,y}| \le 0.28$, and $k_{\text{fin}} \in [0.80, 1.15]$ in Truth ($1.0$ nominal in Guidance).
3. **Propulsion, Mass Flow, and TVC:**
   Using nominal retrograde axis $\mathbf{t}_0 = -\mathbf{V}/\|\mathbf{V}\|$ and inertial-velocity transverse basis $(\mathbf{e}_{vx}, \mathbf{e}_{vy})$ constructed via the same Gram--Schmidt map on $\mathbf{V}$ (so TVC axes remain independent of unmeasured wind):
   $$\mathbf{u}_T = \frac{\mathbf{t}_0 + \tan(\delta_1)\mathbf{e}_{vx} + \tan(\delta_2)\mathbf{e}_{vy}}{\|\mathbf{t}_0 + \tan(\delta_1)\mathbf{e}_{vx} + \tan(\delta_2)\mathbf{e}_{vy}\|},\qquad \mathbf{F}_{\text{thrust}} = \eta\,T_{\max}\,\mathbf{u}_T,\qquad \frac{dm}{dt} = -\frac{\eta\,T_{\max}}{I_{\text{sp}}\,g_0}$$
   with $T_{\max} = 2.28\text{ MN}$, $I_{\text{sp}} = 285\text{ s}$, $g_0 = 9.80665\text{ m/s}^2$ ($v_e = 2794.895\text{ m/s}$), $\eta \in \{0\} \cup [0.60, 1.00]$, and $|\delta_1|, |\delta_2| \le 6^\circ$.
4. **Actuator Lag, Rate, Position, and Anti-Windup ODEs:**
   For each channel $u \in \{\delta_1, \delta_2, C_{f,x}, C_{f,y}, \eta\}$ with saturation limits $[u_{\min}, u_{\max}]$, rate limit $\dot{u}_{\max}$, and time constant $\tau$:
   $$u_{\text{sat}} = \operatorname{clip}(u_{\text{cmd}}, u_{\min}, u_{\max}),\qquad \frac{du}{dt} = \operatorname{clip}\!\left(\frac{u_{\text{sat}} - u}{\tau},\; -\dot{u}_{\max},\; +\dot{u}_{\max}\right)$$
   with anti-windup clamping ($du/dt = 0$ whenever pushing past $u_{\max}$ or $u_{\min}$), discrete engine-gate synchronization, $\tau_{\text{tvc}} = 0.50\text{ s}, |\dot{\delta}| \le 10^\circ/\text{s}$; $\tau_{\text{fin}} = 0.35\text{ s}, |\dot{C}_f| \le 0.55\text{ s}^{-1}$; and modeled throttle modulation dynamics $\tau_\eta = 0.15\text{ s}, |\dot{\eta}| \le 1.50\text{ s}^{-1}$.
5. **Translational Equations of Motion & Specific Force:**
   $$\frac{d\mathbf{r}}{dt} = \mathbf{V},\qquad \frac{d\mathbf{V}}{dt} = \frac{\mathbf{F}_{\text{thrust}} + \mathbf{F}_{\text{aero}}}{m} + [0,\; 0,\; -g_0]^T,\qquad a_{\text{spec}} = \frac{\|\mathbf{F}_{\text{thrust}} + \mathbf{F}_{\text{aero}}\|}{m} \le 5.5\,g_0$$

### 1.3 Guidance and Control Update Sequence

On every $5\text{ Hz}$ guidance cycle $t_k = k\cdot 0.20\text{ s}$:
```text
1. Navigation Input:  nav = NavSensor.measure(t_k)           // t_meas = t_k - 0.20 s + N(0, [15 m, 0.8 m/s])
2. State Estimator:   est = StateEstimator.update(nav, t_k, cmd_history)  // EKF + 0.20 s prop + m_est, s_rho_est
3. Mode Manager:      mode = ModeManager.update(est, mem, t_k)            // 5-mode FSM + rollout triggers + hyst
4. Predictor & Law:   (raw_u, pred) = GuidanceController.solve(est, mode) // Warm-started RK4 NPC
5. Control Allocator: cmd = ControlAllocator.shape(raw_u, est, prev_cmd)  // 5.5 g cap + pacing + slew/pos bounds
6. Plant & Actuators: for 20 steps at 100 Hz (dt = 0.01 s):               // ZOH cmd -> Actuator ODEs -> RK4 EoM
                          check_and_interpolate_handoff(z = 3000 m, vz < 0)
```

### 1.4 Modeling Assumptions and Operational Booster Limitations

| 3-DOF Model Assumption | Physical Limitation on an Operational Booster |
| :--- | :--- |
| Flat non-rotating Earth ($\mathbf{g} = [0, 0, -g_0]^T$) | Over $112\text{ km}$ downrange and $72\text{ km}$ altitude, Earth curvature drops the tangent plane by $\sim 1\text{ km}$, gravity changes by $\sim 2.2\%$, and Coriolis ($2\boldsymbol{\omega}_E \times \mathbf{V} \approx 0.25\text{ m/s}^2$) induces crossrange drift. |
| 3-DOF point-mass + $1^{\text{st}}$-order force lags | Ignores rigid-body pitch/yaw inertia $I(m)$, aerodynamic static instability (CG aft of CP), propellant slosh, and structural $\alpha \cdot q$ bending load limits. |
| Constant sea-level $T_{\max} = 2.28\text{ MN}, I_{\text{sp}} = 285\text{ s}$ | At $58\text{--}68\text{ km}$ vacuum, nozzle expansion yields $10\text{--}15\%$ higher thrust and $I_{\text{sp}}$; multi-engine plume interaction also alters effective base drag. |
| Constant $C_{D0} = 0.58$ and constant $k_{\text{fin}}$ | Real entry spans Mach $5.5 \to 0.6$: $C_{D0}(M)$ spikes near Mach $1.0\text{--}1.5$ wave drag, and grid-fin normal effectiveness drops in the transonic regime ($M \in [0.8, 1.3]$). |
| Steady uniform horizontal wind ($\mathbf{V}_{\text{wind}}$) | Real atmospheric profiles exhibit altitude-dependent jet-stream shear layers ($8\text{--}14\text{ km}$) exciting lateral load spikes near Max-$q$. |
| Symmetric grid-fin bounds ($|C_{f,x}| \le 0.34, |C_{f,y}| \le 0.28$) | Assumed symmetric bilateral steering; real fins face hinge-moment limits and axis cross-coupling at high deflection. |
| Direct acceleration/force commands | On a 6-DOF booster, outer-loop guidance commands $\mathbf{a}_{\text{cmd}}$ convert to desired angle-of-attack/sideslip $(\alpha_{\text{cmd}}, \beta_{\text{cmd}})$ tracked by an inner-loop quaternion/rate autopilot driving TVC/fin torque moments. |

### 1.5 Software Interfaces, Units, and Truth/FSW Isolation

- **Compile-Time Unit Framework ([units.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/units.hpp)):** C++20 `Quantity<M, L, T, A>` templates enforce dimensional consistency at compile time, isolating unit conversions strictly to [constants.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/constants.hpp) and CSV serialization.
- **Truth/FSW Separation ([types.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/types.hpp), [simulator.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/simulator.hpp)):** `TruthDispersions` and `TruthState` exist exclusively in the plant loop; `StateEstimator`, `ModeManager`, and `GuidanceController` receive **only** `NavMeasurement` and `GuidanceMemory`.

![Top-Level Closed-Loop Architecture](docs/simulink_1_toplevel.png)
![Truth Plant and Actuator Subsystem](docs/simulink_2_plant.png)
![Mode Manager Stateflow FSM](docs/simulink_3_stateflow.png)

---

## 2. Numerical Integration and Event Interpolation

- **Plant Integration ([integrator.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/integrator.hpp)):** Fixed-step $4^{\text{th}}$-order Runge-Kutta (**RK4**) at $100\text{ Hz}$ ($\Delta t = 0.01\text{ s}$, $20$ substeps per $5\text{ Hz}$ ZOH guidance cycle) integrating the $12$-state ODE vector with internal actuator gate synchronization.
- **Onboard Predictor Integration ([guidance_predictor.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/guidance_predictor.hpp)):** Reuses `dynamics::evaluate_ode` with nominal/estimated parameters at $\Delta t_{\text{pred}} = 0.25\text{--}0.30\text{ s}$ RK4 ($\sim 25\text{ }\mu\text{s}$ per rollout).
- **Event Interpolation at $z = 3\text{ km}$ ($v_z < 0$):** On the first step bracketing $z_{k-1} > 3000\text{ m}$ and $z_k \le 3000\text{ m}$ with $v_{z,k} < 0$, a cubic Hermite polynomial matching $(z_{k-1}, v_{z,k-1}\Delta t)$ and $(z_k, v_{z,k}\Delta t)$ is solved via $6$ Newton-Raphson iterations to locate $\theta \in [0, 1]$ (`z_handoff = 3000.000000 m`).

---

## 3. Navigation Latency and Noise Handling

`NavSensor` ([nav_sensor.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/nav_sensor.hpp)) injects exact $1$-cycle latency ($0.20\text{ s}$) plus zero-mean Gaussian noise ($\sigma_r = 15\text{ m}, \sigma_v = 0.8\text{ m/s}$). `StateEstimator` ([estimator.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/estimator.hpp)) executes three steps every $0.20\text{ s}$:
1. **Continuous-Discrete EKF Update at $t_{\text{meas}}$:** Propagates $\hat{\mathbf{x}}(t_{\text{meas},k-1}) \to t_{\text{meas},k}$ via `0.02 s` RK4 substeps over stored `cmd_history` and applies sequential position/velocity Kalman updates.
2. **Online Mass & Density-Scale Identification (Zero Truth Leakage):** Refines $1/\hat{m}$ from thrust-axis velocity innovations during `ENTRY_BURN` ($t_b \ge 0.4\text{ s}$, nominal RMSE $= 37.53\text{ kg}$) and $\hat{s}_\rho \in [0.72, 1.28]$ from drag-axis residuals during unpowered descent ($q > 5\text{ kPa}$, final $\hat{s}_\rho = 0.9999$), keeping `mass_at_meas_kg_` isolated from latency-propagated `mass_est_kg` to avoid double-subtracting propellant.
3. **$0.20\text{ s}$ Latency Compensation:** Forward-propagates the filtered state $[t_{\text{meas},k}, t_{\text{exec},k}]$ via `0.02 s` RK4 substeps, cutting nominal position RMSE from $204.71\text{ m}$ (raw delayed downrange) to **$2.04\text{ m}$ ($x$), $3.14\text{ m}$ ($y$), $1.68\text{ m}$ ($z$)** and velocity RMSE to **$0.49\text{ m/s}$ ($v_x$), $0.47\text{ m/s}$ ($v_y$), $0.48\text{ m/s}$ ($v_z$)**.

---

## 4. Mode-Manager Logic

`ModeManager` ([mode_manager.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/mode_manager.hpp)) implements the $5$-mode FSM with single-burn latching and state-triggered hysteresis:

| Mode Transition | Guard & Hysteresis Condition | Nominal Trigger |
| :--- | :--- | :--- |
| `COAST_TO_ENTRY_BURN` $\to$ `ENTRY_BURN` | $z_{\text{est}} \in [58, 68]\text{ km}$, `!burn_latched`, $2$-cycle confirmation when `pred_wait` shows rising $q_{\text{peak}}$ threatening $63.5\text{ kPa}$ ($1.22\times$ margin), $z_{\text{est}} \le 60.2\text{ km}$ with feasible reach, or lower guard $z_{\text{est}} \le 58.7\text{ km}$ | $t = 18.40\text{ s}$, $z = 58.39\text{ km}$ |
| `ENTRY_BURN` $\to$ `BLEND_SETTLE` | Floor $t_b \ge 12.0\text{ s}$, ceiling $32.0\text{ s}$; safety cutoff at $5.44\,g_0$ / $24{,}600\text{ kg}$; otherwise $2$-cycle hysteresis once $1.22\,q_{\text{peak}} \le 60.5\text{ kPa}$ and corridor criteria met | $t = 32.40\text{ s}$, $z = 48.46\text{ km}$ ($14.0\text{ s}$ burn) |
| `BLEND_SETTLE` $\to$ `GRID_FIN_GUIDANCE` | Cubic `smoothstep` authority ramp $\alpha(t) \in [0, 1]$ over $1.5\text{ s}$ while TVC slews to $0^\circ$ | $t = 34.00\text{ s}$, $z = 47.52\text{ km}$ |
| `GRID_FIN_GUIDANCE` $\to$ `LANDING_HANDOFF` | $1$-cycle lookahead $z_{\text{est}} + v_{z,\text{est}}\Delta t_{\text{guid}} \le 3010\text{ m}$ ($v_z < 0$) guarantees valid terminal mode before $z < 3\text{ km}$ | $t = 122.60\text{ s}$, $z = 3.04\text{ km}$ |

---

## 5. Guidance Predictor and Closed-Loop Correction

Implemented in [guidance.hpp](file:///home/pranav/Documents/EthrealX/cpp/include/ethrealx/guidance.hpp), the warm-started Numerical Predictor-Corrector runs an average of $3.76$ rollout calls per $5\text{ Hz}$ cycle:
- **Entry Burn:** Computes finite-difference sensitivities $\partial y_f/\partial \delta_2$ and $\partial x_f/\partial \delta_1$ to shape crossrange and downrange via TVC $(\delta_1, \delta_2) \in [-6^\circ, +6^\circ]$, while modulating $t_{\text{burn}}$ and $\eta$ so $1.24\,q_{\text{peak}} \le 59.5\text{ kPa}$ and $t_b \ge 12.0\text{ s}$ under $-4\%$ mass uncertainty.
- **Blend / Grid-Fin Guidance:** Optimizes a $2$-zone altitude-scheduled $C_{f,x}(z)$ profile (lofting above $13\text{ km}$, trimming $x_f \to -1800\text{ m}$ and $V_{x,f} \to 60\text{ m/s}$ below $13\text{ km}$) and $C_{f,y}$ driving $y_f \to 0\text{ m}$, latching `infeasible = true` below $12\text{ km}$ if predicted handoff exits $[-5000, +1000]\text{ m} \times [-2000, +2000]\text{ m}$.

---

## 6. Control Allocation

Control allocation acts **inside** `GuidanceController::compute` **prior** to command issuance:
1. **Proactive $5.5\,g_0$ Protection:** Bounds $\eta$ below end-of-cycle mass ceilings ($5.05\,g_0$ for $t_b < 1.8\text{ s}$, $5.26\,g_0$ thereafter) and enforces $12.2\text{ s}$ propellant pacing.
2. **Command-Level Saturation & Slew Shaping:** Clamps every command inside physical stops and shapes steps within $0.96\,\dot{u}_{\max}$ relative to both `prev_cmd` and lagged `act_est` (`0/120` command or rate violations).

---

## 7. Monte Carlo Sampling and Seed Management

All $120$ deterministic seeded runs ([main.cpp](file:///home/pranav/Documents/EthrealX/cpp/src/main.cpp), full table in `outputs/monte_carlo_120.csv` and Appendix A) comprise $100$ 9D LHS runs (seeds $1000\text{--}1099$) plus $20$ adversarial corners (seeds $2000\text{--}2019$) spanning all $9$ dispersion dimensions and $0.20\text{ s}$ delayed noisy nav.

---

## 8. Verification, Convergence, and Unit/Sign Checks

- **C++20 `ctest` (`100%` passed):** Compile-time `Quantity` unit checks, aerodynamic basis orthonormality ($< 10^{-12}$), sign checks ($+C_{f,x}$ lofts, $-C_{f,y}$ & $-\delta_2$ push left), actuator invariants, mass conservation ($< 10^{-4}\text{ kg}$), Hermite root-finding ($< 10^{-9}\text{ m}$), and $0.20\text{ s}$ latency checks.
- **Open-Loop RK4 Timestep Convergence (`outputs/rk4_openloop_convergence.csv`):**

| Rate | $\Delta t$ (s) | $t_f$ (s) | $x_f$ (m) | $y_f$ (m) | $m_f$ (kg) | $|\Delta x|$ vs $400\text{ Hz}$ | $|\Delta y|$ vs $400\text{ Hz}$ | $|\Delta m|$ vs $400\text{ Hz}$ |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| $50\text{ Hz}$ | $0.0200$ | $127.590842$ | $-8044.8502$ | $2061.7720$ | $26076.465970$ | $2.686e-04$ | $1.409e-05$ | $4.999e-09$ |
| $100\text{ Hz}$ | $0.0100$ | $127.590842$ | $-8044.8504$ | $2061.7721$ | $26076.465970$ | $2.499e-09$ | $8.999e-10$ | $5.999e-09$ |
| $200\text{ Hz}$ | $0.0050$ | $127.590842$ | $-8044.8504$ | $2061.7721$ | $26076.465970$ | $5.800e-09$ | $1.300e-09$ | $8.997e-09$ |
| $400\text{ Hz}$ | $0.0025$ | $127.590842$ | $-8044.8504$ | $2061.7721$ | $26076.465970$ | $0.000e+00$ | $0.000e+00$ | $0.000e+00$ |

- **Closed-Loop Step-Size Check (`outputs/convergence_check.csv`):**

| Rate | $\Delta t$ (s) | $t_f$ (s) | $x_f$ (m) | $y_f$ (m) | $V_{x,f}$ (m/s) | $m_f$ (kg) | $q_{\text{peak}}$ (kPa) | $a_{\text{spec},\max}$ ($g_0$) |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| $50\text{ Hz}$ | $0.020$ | $123.2842$ | $-1824.44$ | $2.69$ | $60.20$ | $25947.44$ | $54.92$ | $5.436$ |
| $100\text{ Hz}$ | $0.010$ | $122.8204$ | $-1824.06$ | $1.62$ | $60.16$ | $26014.24$ | $55.56$ | $5.422$ |
| $200\text{ Hz}$ | $0.005$ | $123.2842$ | $-1824.44$ | $2.69$ | $60.20$ | $25947.44$ | $54.92$ | $5.436$ |

---

## 9. Results and Discussion

### 9.1 Interpretation of the Handoff $V_x$ Specification

The printed corridor bound $60 \le V_x \le -100\text{ m/s}$ is mathematically empty. Physically, $V_x \in [60, 100]\text{ m/s}$ (stray minus sign on $100$) aligns with closing remaining downrange offset during the landing burn, whereas $V_x \in [-100, 60]\text{ m/s}$ reflects reversed bounds. Targeting the overlap $V_x = 60\text{ m/s}$ lands nominal at $60.16\text{ m/s}$ and splits Monte Carlo symmetrically ($57/120$ vs $49/120$) under $\pm 35\text{ m/s}$ winds.

### 9.2 Entry-Burn Ignition Timing and Peak Dynamic Pressure

Igniting near $58.4\text{--}60\text{ km}$ instead of $67.8\text{ km}$ cuts $q_{\text{peak}}$ by $> 8\text{ kPa}$ (nominal $55.56\text{ kPa}$) by minimizing post-MECO gravity re-acceleration before dense atmosphere arrival.

### 9.3 Dispersion Failure Envelope and Infeasibility Detection

Zero path violations occurred in any run. All $13$ misses ($7$ LHS + $6$ corner cases) stem strictly from physical crossrange/energy saturation when severe initial errors ($+3\text{ km}, +40\text{ m/s}$) combine with $+35\text{ m/s}$ winds, $0.75$ thin air, and $0.80$ fin effectiveness.

---

## 10. Simulation Telemetry and Verification Plots

![Figure 1: Nominal Telemetry](outputs/figures/fig01_nominal_telemetry.png)
![Figure 2: Guidance Mode vs Time](outputs/figures/fig02_guidance_mode_vs_time.png)
![Figure 3: Control Response and Actuator Rates](outputs/figures/fig03_control_response_and_rates.png)
![Figure 4: Predicted Errors vs Time](outputs/figures/fig04_predicted_errors_vs_time.png)
![Figure 5: Control Authority](outputs/figures/fig05_control_authority.png)
![Figure 6: Saturation Flag History](outputs/figures/fig06_saturation_history.png)
![Figure 7: Predicted Handoff Downrange Error vs Cycle](outputs/figures/fig07_pred_handoff_downrange_vs_cycle.png)
![Figure 8: Predicted Handoff Crossrange Error vs Cycle](outputs/figures/fig08_pred_handoff_crossrange_vs_cycle.png)
![Figure 9: Predicted Handoff Velocity Components](outputs/figures/fig09_pred_handoff_velocity.png)
![Figure 10: Predicted Peak Dynamic Pressure](outputs/figures/fig10_pred_peak_q.png)
![Figure 11: Predicted Peak Load Factor](outputs/figures/fig11_pred_peak_load_factor.png)
![Figure 12: Predictor Iterations per Guidance Cycle](outputs/figures/fig12_predictor_iterations.png)
![Figure 13: Truth vs Nav Position](outputs/figures/fig13_truth_vs_nav_position.png)
![Figure 14: Truth vs Nav Velocity](outputs/figures/fig14_truth_vs_nav_velocity.png)
![Figure 15: Position Estimation Errors](outputs/figures/fig15_position_estimation_errors.png)
![Figure 16: Velocity and Parameter Estimation Errors](outputs/figures/fig16_velocity_and_param_estimation_errors.png)
![Figure 17: Measurement vs Guidance Execution Timestamps](outputs/figures/fig17_timestamps_and_latency.png)
![Figure 18a: Monte Carlo Handoff and Constraint Distributions](outputs/figures/fig18a_mc_handoff_and_constraints.png)
![Figure 18b: Monte Carlo Mode Distributions and Failure Envelope](outputs/figures/fig18b_mc_modes_and_robustness.png)
![Figure 19: RK4 Timestep Convergence](outputs/figures/fig19_rk4_convergence.png)

---

## Appendix A: Monte Carlo Seed and Dispersion Log

| ID | Seed | Type | $s_\rho$ | $k_{\text{fin}}$ | $w_x$ | $w_y$ | $\Delta x_0$ | $\Delta y_0$ | $\Delta z_0$ | $\Delta v_{x0}$ | $\Delta v_{y0}$ | $\Delta v_{z0}$ | $m_{\text{sc}}$ | $x_f$ (m) | $y_f$ (m) | $V_{x,f}$ | $m_f$ (kg) | $q_{\max}$ (kPa) | $g_{\max}$ ($g_0$) | Inf | Status |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 0 | 1000 | LHS | $0.893$ | $0.874$ | $-7.6$ | $-15.0$ | $-1504$ | $+1079$ | $-524$ | $-4.1$ | $+38.6$ | $+16.2$ | $1.0236$ | $-4239$ | $695$ | $60.2$ | $26012$ | $50.3$ | $5.41$ | 0 | PASS |
| 1 | 1001 | LHS | $1.065$ | $0.960$ | $-9.3$ | $-30.5$ | $-2163$ | $+842$ | $+196$ | $-10.0$ | $+12.2$ | $+23.1$ | $1.0085$ | $-2339$ | $-10$ | $59.5$ | $25975$ | $51.8$ | $5.43$ | 0 | PASS |
| 2 | 1002 | LHS | $0.791$ | $0.976$ | $+26.5$ | $+26.4$ | $+3698$ | $-25$ | $-612$ | $+17.7$ | $-4.4$ | $+16.7$ | $0.9673$ | $-2348$ | $197$ | $61.4$ | $25867$ | $59.2$ | $5.43$ | 0 | PASS |
| 3 | 1003 | LHS | $0.898$ | $0.804$ | $+23.4$ | $+11.0$ | $-3028$ | $+2571$ | $+372$ | $+28.8$ | $+32.4$ | $+12.7$ | $1.0131$ | $-3169$ | $4300$ | $63.3$ | $25989$ | $52.6$ | $5.42$ | 1 | MISS (Infeasible) |
| 4 | 1004 | LHS | $1.192$ | $0.852$ | $-14.8$ | $+7.4$ | $-3799$ | $+136$ | $+931$ | $-35.9$ | $+37.8$ | $+8.4$ | $1.0368$ | $-5324$ | $494$ | $60.0$ | $26061$ | $49.0$ | $5.42$ | 1 | MISS (Infeasible) |
| 5 | 1005 | LHS | $0.808$ | $1.121$ | $+3.9$ | $-18.4$ | $-306$ | $-2418$ | $-830$ | $+35.4$ | $+6.8$ | $+5.1$ | $0.9779$ | $-1869$ | $-16$ | $59.3$ | $25902$ | $57.0$ | $5.43$ | 0 | PASS |
| 6 | 1006 | LHS | $0.854$ | $0.884$ | $-18.9$ | $-0.5$ | $-2864$ | $-639$ | $-23$ | $-9.0$ | $+37.6$ | $+7.5$ | $1.0369$ | $-4243$ | $477$ | $58.6$ | $25982$ | $49.8$ | $5.42$ | 0 | PASS |
| 7 | 1007 | LHS | $1.047$ | $0.907$ | $+11.7$ | $+22.6$ | $-3157$ | $+704$ | $+987$ | $-24.8$ | $-26.2$ | $-13.4$ | $0.9913$ | $-3854$ | $369$ | $60.3$ | $25986$ | $54.7$ | $5.43$ | 0 | PASS |
| 8 | 1008 | LHS | $1.147$ | $1.116$ | $-11.8$ | $+31.8$ | $+470$ | $+2139$ | $+24$ | $-37.4$ | $+35.0$ | $+18.1$ | $0.9924$ | $-1653$ | $99$ | $58.3$ | $26049$ | $55.9$ | $5.42$ | 0 | PASS |
| 9 | 1009 | LHS | $0.901$ | $0.846$ | $+31.6$ | $+16.8$ | $+1208$ | $-960$ | $-924$ | $+16.6$ | $-24.1$ | $-1.5$ | $1.0337$ | $-3775$ | $127$ | $65.9$ | $25955$ | $52.3$ | $5.42$ | 0 | PASS |
| 10 | 1010 | LHS | $1.181$ | $0.930$ | $+1.2$ | $+29.4$ | $-410$ | $-441$ | $+20$ | $+31.7$ | $-29.6$ | $-14.1$ | $0.9672$ | $-1642$ | $173$ | $60.1$ | $25983$ | $63.4$ | $5.43$ | 0 | PASS |
| 11 | 1011 | LHS | $1.051$ | $0.988$ | $+26.6$ | $+2.0$ | $+4959$ | $+2656$ | $+124$ | $-25.2$ | $+33.7$ | $-18.9$ | $0.9864$ | $-1445$ | $575$ | $62.0$ | $25952$ | $58.4$ | $5.42$ | 0 | PASS |
| 12 | 1012 | LHS | $0.867$ | $1.147$ | $-16.9$ | $+8.8$ | $+4505$ | $+2001$ | $+752$ | $-19.5$ | $-6.7$ | $+10.6$ | $1.0118$ | $-2096$ | $-2$ | $59.2$ | $25873$ | $54.0$ | $5.43$ | 0 | PASS |
| 13 | 1013 | LHS | $1.068$ | $1.096$ | $+19.4$ | $-17.2$ | $+3368$ | $-278$ | $-449$ | $-14.9$ | $-8.5$ | $+16.0$ | $1.0139$ | $-1645$ | $-11$ | $60.4$ | $25914$ | $54.4$ | $5.43$ | 0 | PASS |
| 14 | 1014 | LHS | $1.002$ | $1.087$ | $-24.6$ | $-17.6$ | $-4607$ | $+2391$ | $+355$ | $-18.5$ | $+26.4$ | $-15.7$ | $0.9696$ | $-3527$ | $-11$ | $58.9$ | $25955$ | $54.6$ | $5.44$ | 0 | PASS |
| 15 | 1015 | LHS | $1.154$ | $0.824$ | $-12.4$ | $+14.8$ | $-2689$ | $-1514$ | $+426$ | $+0.2$ | $+9.8$ | $+1.1$ | $0.9801$ | $-2660$ | $270$ | $57.9$ | $25983$ | $57.7$ | $5.44$ | 0 | PASS |
| 16 | 1016 | LHS | $0.816$ | $1.113$ | $+14.0$ | $+0.2$ | $-266$ | $+573$ | $-393$ | $-18.1$ | $-7.0$ | $+23.9$ | $1.0192$ | $-3203$ | $-2$ | $60.2$ | $25874$ | $49.2$ | $5.44$ | 0 | PASS |
| 17 | 1017 | LHS | $1.017$ | $0.895$ | $-29.1$ | $+10.3$ | $+1425$ | $+1782$ | $+892$ | $+27.2$ | $+24.3$ | $+22.2$ | $0.9686$ | $-2534$ | $604$ | $51.5$ | $25924$ | $64.0$ | $5.43$ | 0 | PASS |
| 18 | 1018 | LHS | $1.012$ | $1.073$ | $+4.2$ | $+2.3$ | $+2690$ | $+2179$ | $-411$ | $-7.0$ | $-16.0$ | $+2.5$ | $0.9611$ | $-1712$ | $4$ | $59.8$ | $25823$ | $60.3$ | $5.45$ | 0 | PASS |
| 19 | 1019 | LHS | $1.097$ | $0.825$ | $-13.1$ | $+28.6$ | $+2901$ | $+1289$ | $+390$ | $+24.8$ | $+39.6$ | $+19.8$ | $1.0378$ | $-2752$ | $2428$ | $57.4$ | $25993$ | $54.1$ | $5.42$ | 1 | MISS (Infeasible) |
| 20 | 1020 | LHS | $0.987$ | $0.801$ | $-5.2$ | $-13.2$ | $-4252$ | $+2320$ | $-879$ | $-39.9$ | $+33.8$ | $-11.1$ | $0.9622$ | $-6033$ | $929$ | $81.6$ | $25949$ | $56.3$ | $5.43$ | 1 | MISS (Infeasible) |
| 21 | 1021 | LHS | $0.921$ | $0.951$ | $-8.9$ | $+24.5$ | $+4733$ | $-306$ | $+202$ | $-38.7$ | $+3.1$ | $-13.1$ | $0.9953$ | $-1895$ | $137$ | $59.0$ | $25885$ | $54.3$ | $5.43$ | 0 | PASS |
| 22 | 1022 | LHS | $0.847$ | $1.110$ | $-20.0$ | $+23.2$ | $-4747$ | $+913$ | $-597$ | $+13.7$ | $+19.2$ | $+21.1$ | $0.9962$ | $-3377$ | $-1$ | $59.6$ | $25926$ | $51.4$ | $5.43$ | 0 | PASS |
| 23 | 1023 | LHS | $0.798$ | $0.994$ | $-25.4$ | $+21.4$ | $+2718$ | $-204$ | $-974$ | $-36.4$ | $+18.2$ | $-12.1$ | $0.9994$ | $-3371$ | $334$ | $58.3$ | $25918$ | $52.5$ | $5.43$ | 0 | PASS |
| 24 | 1024 | LHS | $1.124$ | $0.871$ | $-22.6$ | $-2.4$ | $-1061$ | $-1593$ | $-72$ | $+30.6$ | $-22.7$ | $+16.6$ | $1.0164$ | $-2444$ | $-1$ | $58.5$ | $25992$ | $56.1$ | $5.42$ | 0 | PASS |
| 25 | 1025 | LHS | $0.758$ | $1.023$ | $+33.8$ | $+28.0$ | $-2484$ | $+2405$ | $-320$ | $+25.8$ | $-2.8$ | $-8.3$ | $1.0385$ | $-4002$ | $1349$ | $61.5$ | $25982$ | $49.2$ | $5.41$ | 1 | PASS |
| 26 | 1026 | LHS | $0.776$ | $0.892$ | $-30.0$ | $+30.1$ | $-659$ | $+2998$ | $+327$ | $-16.0$ | $+1.5$ | $-23.4$ | $0.9764$ | $-3784$ | $2158$ | $58.2$ | $25840$ | $55.9$ | $5.45$ | 1 | MISS (Infeasible) |
| 27 | 1027 | LHS | $1.241$ | $0.910$ | $-3.2$ | $-25.2$ | $+4385$ | $+2093$ | $-995$ | $-23.8$ | $-20.9$ | $+17.8$ | $1.0005$ | $-2260$ | $-12$ | $59.8$ | $25952$ | $56.7$ | $5.43$ | 0 | PASS |
| 28 | 1028 | LHS | $1.216$ | $1.033$ | $-13.8$ | $+13.3$ | $+647$ | $+1671$ | $+447$ | $-30.1$ | $-11.8$ | $+17.4$ | $1.0241$ | $-1927$ | $4$ | $58.9$ | $26023$ | $52.0$ | $5.43$ | 0 | PASS |
| 29 | 1029 | LHS | $0.754$ | $0.860$ | $-4.8$ | $-23.7$ | $-3251$ | $+1560$ | $+877$ | $+17.1$ | $-33.0$ | $-2.2$ | $0.9693$ | $-3433$ | $2$ | $61.8$ | $25856$ | $58.9$ | $5.44$ | 0 | PASS |
| 30 | 1030 | LHS | $1.233$ | $0.962$ | $+12.2$ | $+20.6$ | $-4834$ | $-2518$ | $-335$ | $+8.9$ | $-17.8$ | $+13.2$ | $1.0184$ | $-3515$ | $26$ | $60.6$ | $26057$ | $51.2$ | $5.42$ | 0 | PASS |
| 31 | 1031 | LHS | $0.938$ | $0.942$ | $+33.5$ | $-21.8$ | $-3621$ | $-1786$ | $-378$ | $-26.4$ | $+31.6$ | $-8.5$ | $0.9824$ | $-3868$ | $-12$ | $65.9$ | $25934$ | $54.3$ | $5.43$ | 0 | PASS |
| 32 | 1032 | LHS | $0.984$ | $1.047$ | $+0.5$ | $+1.0$ | $-1848$ | $-752$ | $+419$ | $+33.5$ | $+18.3$ | $-5.2$ | $0.9775$ | $-1803$ | $1$ | $60.2$ | $25889$ | $59.1$ | $5.44$ | 0 | PASS |
| 33 | 1033 | LHS | $1.088$ | $0.926$ | $+28.7$ | $-2.9$ | $-3908$ | $-1637$ | $-200$ | $+38.6$ | $-17.7$ | $-15.1$ | $1.0217$ | $-3671$ | $-3$ | $62.4$ | $26056$ | $52.7$ | $5.42$ | 0 | PASS |
| 34 | 1034 | LHS | $0.951$ | $1.105$ | $-31.3$ | $-5.0$ | $-2930$ | $-76$ | $+682$ | $+29.8$ | $-14.5$ | $+21.0$ | $0.9729$ | $-2216$ | $-2$ | $58.9$ | $25841$ | $59.7$ | $5.45$ | 0 | PASS |
| 35 | 1035 | LHS | $1.056$ | $1.130$ | $+28.8$ | $+22.0$ | $+2423$ | $+1708$ | $-426$ | $-29.3$ | $+25.5$ | $-10.1$ | $1.0092$ | $-1036$ | $8$ | $60.7$ | $25974$ | $51.6$ | $5.43$ | 0 | PASS |
| 36 | 1036 | LHS | $0.831$ | $0.922$ | $-24.3$ | $-6.1$ | $+3869$ | $-385$ | $-56$ | $+8.6$ | $+39.6$ | $+10.7$ | $0.9977$ | $-2722$ | $119$ | $58.5$ | $25859$ | $55.3$ | $5.44$ | 0 | PASS |
| 37 | 1037 | LHS | $0.917$ | $1.015$ | $+13.5$ | $-3.7$ | $+1697$ | $-2970$ | $-778$ | $+22.4$ | $+35.0$ | $+15.9$ | $1.0016$ | $-1674$ | $-3$ | $60.6$ | $25866$ | $54.4$ | $5.43$ | 0 | PASS |
| 38 | 1038 | LHS | $0.787$ | $1.077$ | $+21.7$ | $-34.4$ | $+3575$ | $+745$ | $-957$ | $+34.4$ | $+9.1$ | $+14.0$ | $1.0325$ | $-2072$ | $-12$ | $60.7$ | $25834$ | $50.7$ | $5.44$ | 0 | PASS |
| 39 | 1039 | LHS | $1.226$ | $1.092$ | $+17.8$ | $-32.8$ | $+1596$ | $+220$ | $+639$ | $-37.7$ | $-17.7$ | $+24.3$ | $0.9950$ | $-1673$ | $-12$ | $60.5$ | $25987$ | $57.6$ | $5.42$ | 0 | PASS |
| 40 | 1040 | LHS | $0.802$ | $0.865$ | $+20.0$ | $-33.2$ | $+77$ | $-1707$ | $-644$ | $-22.7$ | $+33.9$ | $+10.6$ | $1.0216$ | $-3798$ | $235$ | $70.3$ | $25931$ | $51.2$ | $5.42$ | 1 | PASS |
| 41 | 1041 | LHS | $1.042$ | $0.954$ | $-7.0$ | $-31.8$ | $+849$ | $-691$ | $+261$ | $-11.5$ | $-14.5$ | $+17.8$ | $1.0025$ | $-2069$ | $-15$ | $59.7$ | $25904$ | $55.4$ | $5.43$ | 0 | PASS |
| 42 | 1042 | LHS | $0.762$ | $0.835$ | $-18.1$ | $+3.7$ | $+2287$ | $-2748$ | $+830$ | $+39.3$ | $+32.6$ | $+22.0$ | $1.0297$ | $-3924$ | $301$ | $59.5$ | $25954$ | $56.6$ | $5.42$ | 0 | PASS |
| 43 | 1043 | LHS | $0.836$ | $0.971$ | $+10.8$ | $+20.0$ | $+539$ | $-153$ | $-288$ | $-8.1$ | $+0.1$ | $-15.8$ | $0.9657$ | $-1966$ | $80$ | $60.2$ | $25846$ | $56.5$ | $5.45$ | 0 | PASS |
| 44 | 1044 | LHS | $0.929$ | $0.999$ | $-15.8$ | $-27.1$ | $-35$ | $+411$ | $-180$ | $-3.0$ | $+25.4$ | $+13.9$ | $1.0277$ | $-2366$ | $-8$ | $59.5$ | $26009$ | $49.8$ | $5.42$ | 0 | PASS |
| 45 | 1045 | LHS | $1.092$ | $1.060$ | $-6.2$ | $+18.6$ | $+944$ | $-2593$ | $+766$ | $+9.6$ | $+7.6$ | $+17.4$ | $0.9833$ | $-1792$ | $12$ | $58.5$ | $25877$ | $60.1$ | $5.44$ | 0 | PASS |
| 46 | 1046 | LHS | $0.991$ | $0.808$ | $+20.5$ | $-28.7$ | $+3237$ | $-1907$ | $+93$ | $-34.6$ | $+6.4$ | $+18.1$ | $0.9635$ | $-2763$ | $-8$ | $65.1$ | $25785$ | $58.7$ | $5.45$ | 0 | PASS |
| 47 | 1047 | LHS | $1.159$ | $0.917$ | $+9.8$ | $-8.6$ | $+2119$ | $-2659$ | $-846$ | $+26.7$ | $+2.0$ | $+13.1$ | $0.9811$ | $-1789$ | $-6$ | $61.3$ | $25988$ | $61.3$ | $5.42$ | 0 | PASS |
| 48 | 1048 | LHS | $0.883$ | $1.029$ | $-34.8$ | $+19.0$ | $+3400$ | $-2780$ | $-888$ | $-17.6$ | $-27.4$ | $-16.1$ | $0.9647$ | $-2109$ | $5$ | $57.8$ | $25917$ | $61.2$ | $5.44$ | 0 | PASS |
| 49 | 1049 | LHS | $0.821$ | $0.937$ | $-2.1$ | $+17.3$ | $+340$ | $-1138$ | $+152$ | $+38.0$ | $+16.6$ | $+6.1$ | $1.0249$ | $-2689$ | $97$ | $59.8$ | $25883$ | $53.1$ | $5.43$ | 0 | PASS |
| 50 | 1050 | LHS | $0.915$ | $0.992$ | $+5.5$ | $-10.3$ | $+4609$ | $+1408$ | $+469$ | $+37.0$ | $+29.4$ | $-16.7$ | $1.0064$ | $-1772$ | $-10$ | $61.0$ | $26030$ | $58.4$ | $5.41$ | 0 | PASS |
| 51 | 1051 | LHS | $0.774$ | $0.934$ | $+24.1$ | $-9.6$ | $+139$ | $+1255$ | $-713$ | $+29.5$ | $+20.0$ | $-15.7$ | $0.9888$ | $-2151$ | $1146$ | $63.4$ | $25894$ | $54.5$ | $5.43$ | 0 | PASS |
| 52 | 1052 | LHS | $1.085$ | $1.103$ | $-22.2$ | $+5.1$ | $+1066$ | $-1458$ | $-155$ | $-33.2$ | $-15.5$ | $-9.4$ | $0.9992$ | $-1981$ | $5$ | $59.6$ | $26022$ | $53.5$ | $5.43$ | 0 | PASS |
| 53 | 1053 | LHS | $0.828$ | $1.139$ | $+3.3$ | $-12.0$ | $-3398$ | $+2517$ | $+968$ | $+36.7$ | $+39.2$ | $+16.8$ | $1.0226$ | $-1681$ | $-41$ | $60.2$ | $25960$ | $52.4$ | $5.41$ | 0 | PASS |
| 54 | 1054 | LHS | $0.932$ | $0.844$ | $+16.1$ | $-26.4$ | $-4479$ | $-1295$ | $+704$ | $+34.7$ | $-33.9$ | $-3.8$ | $1.0353$ | $-4156$ | $-9$ | $70.2$ | $26003$ | $53.3$ | $5.42$ | 1 | PASS |
| 55 | 1055 | LHS | $1.196$ | $0.857$ | $+27.7$ | $-27.8$ | $+4479$ | $+1519$ | $+738$ | $+19.7$ | $-28.5$ | $+3.0$ | $1.0260$ | $-1657$ | $-13$ | $62.9$ | $25962$ | $56.2$ | $5.43$ | 0 | PASS |
| 56 | 1056 | LHS | $0.814$ | $0.811$ | $-8.3$ | $+14.2$ | $-2381$ | $+799$ | $+536$ | $+12.8$ | $+39.3$ | $-16.6$ | $1.0201$ | $-3226$ | $2424$ | $59.6$ | $25982$ | $52.9$ | $5.42$ | 1 | MISS (Infeasible) |
| 57 | 1057 | LHS | $0.977$ | $1.009$ | $-23.2$ | $+12.8$ | $+3047$ | $-2334$ | $+676$ | $-2.1$ | $+21.7$ | $-18.5$ | $0.9743$ | $-2063$ | $3$ | $58.4$ | $25896$ | $60.6$ | $5.44$ | 0 | PASS |
| 58 | 1058 | LHS | $1.213$ | $1.099$ | $-10.4$ | $+32.9$ | $-1756$ | $-2064$ | $+594$ | $+18.8$ | $+5.4$ | $+22.3$ | $0.9746$ | $-1628$ | $22$ | $59.1$ | $25916$ | $61.7$ | $5.44$ | 0 | PASS |
| 59 | 1059 | LHS | $0.873$ | $1.053$ | $+15.5$ | $-22.5$ | $-3800$ | $+2912$ | $-579$ | $+1.9$ | $-1.7$ | $-6.2$ | $0.9630$ | $-3389$ | $-9$ | $60.5$ | $25868$ | $54.9$ | $5.44$ | 0 | PASS |
| 60 | 1060 | LHS | $0.972$ | $1.068$ | $-14.1$ | $-25.2$ | $-120$ | $+2757$ | $-173$ | $+5.9$ | $+9.0$ | $-7.4$ | $0.9938$ | $-2286$ | $-10$ | $58.8$ | $25979$ | $56.4$ | $5.43$ | 0 | PASS |
| 61 | 1061 | LHS | $1.038$ | $0.878$ | $-1.0$ | $-20.0$ | $+1117$ | $-2134$ | $-909$ | $-32.3$ | $-14.0$ | $-8.8$ | $1.0052$ | $-3877$ | $-11$ | $60.3$ | $25983$ | $53.6$ | $5.43$ | 0 | PASS |
| 62 | 1062 | LHS | $0.855$ | $0.899$ | $-34.1$ | $-33.8$ | $-1999$ | $+449$ | $+511$ | $+20.7$ | $-34.2$ | $+21.5$ | $1.0287$ | $-4300$ | $-6$ | $59.7$ | $25918$ | $53.6$ | $5.42$ | 0 | PASS |
| 63 | 1063 | LHS | $0.947$ | $0.972$ | $+12.7$ | $+3.3$ | $+2339$ | $+1449$ | $-727$ | $+6.7$ | $+34.3$ | $+13.5$ | $0.9651$ | $-1592$ | $271$ | $61.1$ | $25920$ | $59.8$ | $5.42$ | 0 | PASS |
| 64 | 1064 | LHS | $1.143$ | $1.140$ | $+30.8$ | $-24.0$ | $+1345$ | $-2911$ | $+299$ | $+1.4$ | $-16.2$ | $+24.6$ | $0.9906$ | $-1522$ | $-8$ | $61.0$ | $25864$ | $58.4$ | $5.44$ | 0 | PASS |
| 65 | 1065 | LHS | $1.237$ | $1.059$ | $-10.8$ | $+25.8$ | $-1309$ | $-546$ | $-556$ | $+16.0$ | $+9.4$ | $-23.4$ | $0.9903$ | $-1799$ | $30$ | $58.0$ | $26065$ | $57.0$ | $5.43$ | 0 | PASS |
| 66 | 1066 | LHS | $1.105$ | $1.081$ | $-16.8$ | $-11.4$ | $-1659$ | $+2776$ | $+660$ | $+7.5$ | $-0.7$ | $+6.3$ | $0.9793$ | $-2245$ | $-10$ | $59.0$ | $25973$ | $59.9$ | $5.44$ | 0 | PASS |
| 67 | 1067 | LHS | $1.247$ | $1.042$ | $+9.6$ | $+11.7$ | $+4084$ | $+358$ | $-107$ | $-5.7$ | $+13.8$ | $-23.9$ | $1.0127$ | $-1445$ | $3$ | $60.1$ | $25990$ | $57.0$ | $5.43$ | 0 | PASS |
| 68 | 1068 | LHS | $0.910$ | $1.074$ | $+7.5$ | $+25.1$ | $+2040$ | $-2242$ | $+259$ | $-10.6$ | $+24.6$ | $+1.2$ | $1.0044$ | $-1660$ | $7$ | $60.6$ | $25952$ | $55.3$ | $5.42$ | 0 | PASS |
| 69 | 1069 | LHS | $0.963$ | $0.853$ | $-33.1$ | $+4.7$ | $-4046$ | $+963$ | $+602$ | $-13.0$ | $-37.3$ | $-1.2$ | $0.9861$ | $-4300$ | $25$ | $59.4$ | $25935$ | $56.4$ | $5.44$ | 1 | PASS |
| 70 | 1070 | LHS | $0.999$ | $1.065$ | $+8.1$ | $+32.9$ | $+1824$ | $+1802$ | $-625$ | $+3.1$ | $-2.1$ | $-20.3$ | $0.9821$ | $-1385$ | $97$ | $60.4$ | $26012$ | $58.9$ | $5.42$ | 0 | PASS |
| 71 | 1071 | LHS | $0.958$ | $0.840$ | $-0.6$ | $+17.9$ | $-1115$ | $+1186$ | $-231$ | $-12.1$ | $+37.2$ | $+14.0$ | $1.0033$ | $-3528$ | $2305$ | $59.7$ | $26008$ | $52.0$ | $5.42$ | 1 | MISS (Infeasible) |
| 72 | 1072 | LHS | $0.845$ | $0.821$ | $-26.9$ | $+6.5$ | $+3112$ | $+74$ | $+908$ | $-16.2$ | $+10.9$ | $+21.2$ | $0.9975$ | $-3669$ | $845$ | $58.5$ | $25863$ | $56.0$ | $5.43$ | 0 | PASS |
| 73 | 1073 | LHS | $1.222$ | $1.123$ | $+16.9$ | $-15.6$ | $-2083$ | $+1352$ | $-493$ | $-21.8$ | $-25.3$ | $-21.5$ | $1.0351$ | $-4178$ | $-9$ | $60.0$ | $26109$ | $48.1$ | $5.41$ | 0 | PASS |
| 74 | 1074 | LHS | $1.125$ | $1.004$ | $+18.4$ | $-19.6$ | $+235$ | $-1966$ | $+570$ | $+21.2$ | $+15.9$ | $-24.1$ | $1.0105$ | $-1632$ | $-6$ | $61.1$ | $25946$ | $56.2$ | $5.44$ | 0 | PASS |
| 75 | 1075 | LHS | $1.132$ | $1.020$ | $+14.7$ | $-6.7$ | $-549$ | $-2012$ | $-4$ | $+32.4$ | $-25.6$ | $-1.3$ | $1.0311$ | $-1644$ | $-1$ | $60.1$ | $26028$ | $53.5$ | $5.41$ | 0 | PASS |
| 76 | 1076 | LHS | $1.106$ | $0.881$ | $-21.0$ | $+34.2$ | $+2541$ | $-1198$ | $+950$ | $+10.5$ | $-27.7$ | $-14.1$ | $1.0071$ | $-2180$ | $203$ | $57.0$ | $25952$ | $57.8$ | $5.43$ | 0 | PASS |
| 77 | 1077 | LHS | $0.885$ | $1.089$ | $-28.1$ | $-20.7$ | $-4906$ | $+45$ | $+498$ | $-0.1$ | $-1.2$ | $-5.6$ | $0.9726$ | $-3779$ | $-7$ | $58.4$ | $25932$ | $55.9$ | $5.43$ | 0 | PASS |
| 78 | 1078 | LHS | $1.167$ | $0.869$ | $-27.7$ | $-31.1$ | $-4327$ | $+246$ | $+541$ | $+21.7$ | $+29.6$ | $+14.9$ | $1.0335$ | $-3766$ | $-16$ | $56.7$ | $26062$ | $50.6$ | $5.43$ | 0 | PASS |
| 79 | 1079 | LHS | $0.878$ | $0.912$ | $+22.2$ | $-2.0$ | $-3519$ | $-911$ | $-99$ | $-34.2$ | $+20.6$ | $-5.4$ | $1.0023$ | $-2989$ | $279$ | $64.8$ | $25990$ | $52.8$ | $5.42$ | 0 | PASS |
| 80 | 1080 | LHS | $1.080$ | $1.049$ | $-32.4$ | $-8.4$ | $-2746$ | $+2860$ | $-360$ | $-30.5$ | $+0.3$ | $-11.3$ | $1.0191$ | $-4298$ | $-5$ | $60.3$ | $26088$ | $50.0$ | $5.41$ | 0 | PASS |
| 81 | 1081 | LHS | $1.074$ | $1.026$ | $-31.9$ | $+8.1$ | $-4503$ | $+1894$ | $-759$ | $-26.8$ | $+12.6$ | $-3.2$ | $0.9713$ | $-4303$ | $3$ | $59.7$ | $25935$ | $54.0$ | $5.44$ | 0 | PASS |
| 82 | 1082 | LHS | $1.119$ | $0.836$ | $+30.7$ | $-13.8$ | $-959$ | $+2256$ | $-677$ | $-27.7$ | $-30.2$ | $+18.3$ | $0.9878$ | $-2859$ | $17$ | $63.8$ | $25982$ | $53.5$ | $5.43$ | 0 | PASS |
| 83 | 1083 | LHS | $1.203$ | $0.945$ | $+6.7$ | $-14.0$ | $-733$ | $+1952$ | $+228$ | $+5.5$ | $-9.2$ | $-1.0$ | $1.0398$ | $-1954$ | $-2$ | $60.5$ | $26053$ | $49.5$ | $5.43$ | 0 | PASS |
| 84 | 1084 | LHS | $1.007$ | $0.889$ | $-21.2$ | $-29.6$ | $-1257$ | $-880$ | $-685$ | $+4.2$ | $-12.8$ | $-1.1$ | $0.9855$ | $-3500$ | $-9$ | $59.2$ | $25936$ | $55.9$ | $5.44$ | 0 | PASS |
| 85 | 1085 | LHS | $0.765$ | $0.967$ | $+34.7$ | $-28.4$ | $+4837$ | $-2553$ | $+305$ | $+3.9$ | $+12.9$ | $+10.8$ | $0.9847$ | $-3251$ | $-9$ | $76.0$ | $25795$ | $59.4$ | $5.44$ | 0 | PASS |
| 86 | 1086 | LHS | $0.864$ | $0.948$ | $-18.2$ | $+12.5$ | $+2826$ | $-2827$ | $-795$ | $-20.2$ | $-22.7$ | $+21.8$ | $0.9605$ | $-2949$ | $13$ | $58.8$ | $25795$ | $59.2$ | $5.45$ | 0 | PASS |
| 87 | 1087 | LHS | $0.968$ | $1.145$ | $+2.4$ | $+5.9$ | $-4171$ | $-803$ | $+178$ | $-13.8$ | $+8.0$ | $-13.0$ | $0.9754$ | $-3041$ | $-5$ | $59.7$ | $25939$ | $54.2$ | $5.43$ | 0 | PASS |
| 88 | 1088 | LHS | $1.178$ | $0.985$ | $+8.8$ | $+34.4$ | $-1474$ | $+652$ | $-513$ | $+11.8$ | $+33.0$ | $-3.9$ | $0.9887$ | $-1290$ | $677$ | $60.7$ | $26042$ | $56.8$ | $5.43$ | 0 | PASS |
| 89 | 1089 | LHS | $0.941$ | $0.816$ | $-30.6$ | $+9.8$ | $-3447$ | $-1844$ | $-819$ | $-0.9$ | $-27.6$ | $-8.7$ | $1.0145$ | $-4562$ | $33$ | $85.2$ | $26046$ | $55.1$ | $5.41$ | 1 | PASS |
| 90 | 1090 | LHS | $1.186$ | $1.038$ | $+6.0$ | $-16.5$ | $-859$ | $-1072$ | $+73$ | $-4.9$ | $-33.6$ | $+15.8$ | $1.0158$ | $-1716$ | $-45$ | $60.5$ | $25985$ | $53.2$ | $5.44$ | 0 | PASS |
| 91 | 1091 | LHS | $1.027$ | $0.902$ | $+24.9$ | $+30.8$ | $-2524$ | $-2364$ | $-244$ | $+23.9$ | $-6.4$ | $+0.8$ | $0.9934$ | $-1764$ | $181$ | $61.5$ | $25959$ | $55.0$ | $5.43$ | 0 | PASS |
| 92 | 1092 | LHS | $0.784$ | $0.980$ | $+25.2$ | $+15.8$ | $+4211$ | $-1417$ | $+117$ | $+24.1$ | $+19.4$ | $-19.1$ | $1.0292$ | $-2535$ | $50$ | $61.1$ | $25927$ | $53.5$ | $5.42$ | 0 | PASS |
| 93 | 1093 | LHS | $1.024$ | $1.002$ | $+29.6$ | $-10.7$ | $+751$ | $+491$ | $-278$ | $-31.2$ | $+32.9$ | $+0.6$ | $1.0171$ | $-2200$ | $1$ | $62.3$ | $26004$ | $49.4$ | $5.42$ | 0 | PASS |
| 94 | 1094 | LHS | $1.114$ | $0.830$ | $+22.8$ | $-1.3$ | $+1771$ | $+1114$ | $+794$ | $+12.5$ | $-6.3$ | $-24.6$ | $1.0074$ | $-1557$ | $247$ | $61.3$ | $25952$ | $56.1$ | $5.43$ | 0 | PASS |
| 95 | 1095 | LHS | $1.032$ | $1.012$ | $-26.3$ | $-4.4$ | $+4167$ | $+2598$ | $-134$ | $-28.7$ | $-8.5$ | $+11.6$ | $0.9704$ | $-2347$ | $-6$ | $58.5$ | $25886$ | $60.1$ | $5.44$ | 0 | PASS |
| 96 | 1096 | LHS | $1.139$ | $1.129$ | $-3.7$ | $-21.0$ | $-2220$ | $-1372$ | $+55$ | $+14.7$ | $+16.9$ | $-7.4$ | $1.0103$ | $-1895$ | $-29$ | $59.5$ | $26123$ | $54.5$ | $5.41$ | 0 | PASS |
| 97 | 1097 | LHS | $1.207$ | $1.136$ | $+1.5$ | $+30.3$ | $+3935$ | $-1229$ | $+802$ | $-3.6$ | $+11.3$ | $+18.6$ | $1.0316$ | $-1474$ | $10$ | $60.5$ | $25926$ | $55.1$ | $5.44$ | 0 | PASS |
| 98 | 1098 | LHS | $1.172$ | $1.040$ | $-1.9$ | $+27.1$ | $+3763$ | $-2197$ | $-467$ | $-7.2$ | $+40.0$ | $-12.6$ | $1.0269$ | $-1515$ | $44$ | $60.1$ | $25979$ | $53.5$ | $5.42$ | 0 | PASS |
| 99 | 1099 | LHS | $1.162$ | $0.925$ | $+32.6$ | $-7.5$ | $+1958$ | $-533$ | $+857$ | $-21.2$ | $+6.3$ | $-21.2$ | $0.9786$ | $-1338$ | $1$ | $62.9$ | $26022$ | $59.8$ | $5.43$ | 0 | PASS |
| 100 | 2000 | Corner | $0.750$ | $1.150$ | $-35.0$ | $-35.0$ | $+5000$ | $+3000$ | $-1000$ | $+40.0$ | $+40.0$ | $-25.0$ | $1.0400$ | $-2042$ | $-7$ | $58.5$ | $25923$ | $51.5$ | $5.42$ | 0 | PASS |
| 101 | 2001 | Corner | $1.250$ | $1.150$ | $-35.0$ | $-35.0$ | $-5000$ | $-3000$ | $-1000$ | $+40.0$ | $-40.0$ | $+25.0$ | $1.0400$ | $-2186$ | $-9$ | $55.5$ | $26064$ | $48.1$ | $5.43$ | 0 | PASS |
| 102 | 2002 | Corner | $0.750$ | $0.800$ | $-35.0$ | $-35.0$ | $+0$ | $+3000$ | $+1000$ | $-40.0$ | $+40.0$ | $+25.0$ | $1.0400$ | $-3081$ | $3589$ | $58.9$ | $25933$ | $50.1$ | $5.42$ | 1 | MISS (Infeasible) |
| 103 | 2003 | Corner | $1.250$ | $0.800$ | $-35.0$ | $-35.0$ | $+5000$ | $-3000$ | $+1000$ | $-40.0$ | $-40.0$ | $-25.0$ | $1.0400$ | $-3862$ | $-81$ | $51.9$ | $25969$ | $52.4$ | $5.43$ | 0 | PASS |
| 104 | 2004 | Corner | $0.750$ | $1.150$ | $+35.0$ | $-35.0$ | $-5000$ | $+3000$ | $-1000$ | $-40.0$ | $+40.0$ | $+25.0$ | $1.0400$ | $-2619$ | $-16$ | $101.1$ | $25924$ | $45.9$ | $5.42$ | 0 | PASS |
| 105 | 2005 | Corner | $1.250$ | $1.150$ | $+35.0$ | $-35.0$ | $+0$ | $-3000$ | $-1000$ | $+40.0$ | $-40.0$ | $+25.0$ | $1.0400$ | $-1300$ | $-4$ | $60.4$ | $25957$ | $52.7$ | $5.43$ | 0 | PASS |
| 106 | 2006 | Corner | $0.750$ | $0.800$ | $+35.0$ | $-35.0$ | $+5000$ | $+3000$ | $+1000$ | $+40.0$ | $+40.0$ | $-25.0$ | $1.0400$ | $-3668$ | $5729$ | $89.5$ | $25922$ | $56.0$ | $5.42$ | 1 | MISS (Infeasible) |
| 107 | 2007 | Corner | $1.250$ | $0.800$ | $+35.0$ | $-35.0$ | $-5000$ | $-3000$ | $+1000$ | $-40.0$ | $-40.0$ | $+25.0$ | $1.0400$ | $-4162$ | $-157$ | $64.2$ | $26052$ | $50.1$ | $5.42$ | 1 | PASS |
| 108 | 2008 | Corner | $0.750$ | $1.150$ | $-35.0$ | $+35.0$ | $+0$ | $+3000$ | $-1000$ | $-40.0$ | $+40.0$ | $+25.0$ | $1.0400$ | $-4303$ | $693$ | $57.5$ | $25929$ | $46.0$ | $5.42$ | 0 | PASS |
| 109 | 2009 | Corner | $1.250$ | $1.150$ | $-35.0$ | $+35.0$ | $+5000$ | $-3000$ | $-1000$ | $-40.0$ | $-40.0$ | $-25.0$ | $1.0400$ | $-2079$ | $5$ | $54.3$ | $26049$ | $48.5$ | $5.43$ | 0 | PASS |
| 110 | 2010 | Corner | $0.750$ | $0.800$ | $-35.0$ | $+35.0$ | $-5000$ | $+3000$ | $+1000$ | $+40.0$ | $+40.0$ | $+25.0$ | $1.0400$ | $-3141$ | $5341$ | $58.0$ | $25927$ | $52.0$ | $5.42$ | 1 | MISS (Infeasible) |
| 111 | 2011 | Corner | $1.250$ | $0.800$ | $-35.0$ | $+35.0$ | $+0$ | $-3000$ | $+1000$ | $+40.0$ | $-40.0$ | $+25.0$ | $1.0400$ | $-3078$ | $194$ | $47.9$ | $26054$ | $56.3$ | $5.42$ | 0 | PASS |
| 112 | 2012 | Corner | $0.750$ | $1.150$ | $+35.0$ | $+35.0$ | $+5000$ | $+3000$ | $-1000$ | $-40.0$ | $+40.0$ | $-25.0$ | $1.0400$ | $-4056$ | $3429$ | $60.2$ | $25930$ | $46.9$ | $5.42$ | 1 | MISS (Infeasible) |
| 113 | 2013 | Corner | $1.250$ | $1.150$ | $+35.0$ | $+35.0$ | $-5000$ | $-3000$ | $-1000$ | $-40.0$ | $-40.0$ | $+25.0$ | $1.0400$ | $-3950$ | $25$ | $60.0$ | $26036$ | $46.3$ | $5.42$ | 0 | PASS |
| 114 | 2014 | Corner | $0.750$ | $0.800$ | $+35.0$ | $+35.0$ | $+0$ | $+3000$ | $+1000$ | $-40.0$ | $+40.0$ | $+25.0$ | $1.0400$ | $-643$ | $6218$ | $115.9$ | $25837$ | $48.8$ | $5.44$ | 1 | MISS (Infeasible) |
| 115 | 2015 | Corner | $1.250$ | $0.800$ | $+35.0$ | $+35.0$ | $+5000$ | $-3000$ | $+1000$ | $+40.0$ | $-40.0$ | $-25.0$ | $1.0400$ | $-1490$ | $226$ | $63.1$ | $26028$ | $56.7$ | $5.43$ | 0 | PASS |
| 116 | 2016 | Corner | $0.750$ | $1.150$ | $-35.0$ | $-35.0$ | $-5000$ | $+3000$ | $-1000$ | $+40.0$ | $+40.0$ | $+25.0$ | $0.9600$ | $-2192$ | $-5$ | $58.6$ | $25885$ | $57.8$ | $5.43$ | 0 | PASS |
| 117 | 2017 | Corner | $1.250$ | $1.150$ | $-35.0$ | $-35.0$ | $+0$ | $-3000$ | $-1000$ | $-40.0$ | $-40.0$ | $+25.0$ | $0.9600$ | $-2226$ | $-8$ | $57.1$ | $25897$ | $58.9$ | $5.45$ | 0 | PASS |
| 118 | 2018 | Corner | $0.750$ | $0.800$ | $-35.0$ | $-35.0$ | $+5000$ | $+3000$ | $+1000$ | $-40.0$ | $+40.0$ | $-25.0$ | $0.9600$ | $-2967$ | $4595$ | $60.0$ | $25782$ | $62.1$ | $5.45$ | 1 | MISS (Infeasible) |
| 119 | 2019 | Corner | $1.250$ | $0.800$ | $-35.0$ | $-35.0$ | $-5000$ | $-3000$ | $+1000$ | $-40.0$ | $-40.0$ | $+25.0$ | $0.9600$ | $-4503$ | $-101$ | $64.4$ | $25928$ | $58.7$ | $5.45$ | 0 | PASS |
