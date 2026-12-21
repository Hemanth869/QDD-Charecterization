# Actuator Control, Digital Twin Modeling, and Control Optimization Guide
**Steadywin GIM8115-9 (SDC303) Actuator Closed-Loop Architecture & System Identification**

---

## 1. Parameters to Control the Actuators

In our setup, **all control, trajectory, safety, and timing parameters are configured and issued directly from the laptop** via the Python CLI tool ([`applications/joitctrl.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/actuator_sdk_share/applications/joitctrl.py)) over a USB-to-CAN-FD interface.

An example command executed from the laptop terminal illustrates the full set of parameters:

```bash
python3 applications/joitctrl.py --can fdb0 --id 5 \
  --pos 90.0 --vel 0.0 --speed 30.0 \
  --kp 45.0 --kd 2.50 --tff 8.18 \
  --budget 13.1 --duration 6.5 --hold 2.5 --tol 3.0
```

```
+───────────────────────────────────────────────────────────────────────────────────+
|                        LAPTOP CONTROL COCKPIT (joitctrl.py)                       |
|                                                                                   |
|  [TARGET & MOTION]       [CONTROL GAINS]          [SAFETY LEASH]    [STATE LOGIC] |
|   --pos (deg)             --kp (N·m/rad)           --budget (N·m)    --duration(s)|
|   --vel (deg/s)           --kd (N·m·s/rad)                           --hold (s)   |
|   --speed (deg/s)         --tff (N·m)                                --tol (deg)  |
+───────────────────────────────────────────────────────────────────────────────────+
                                         │
                                         │  CAN-FD Packet (46.9 Hz, dt = 21.3 ms)
                                         │  [ p_cmd, v_cmd, Kp, Kd, Tff ]
                                         ▼
+───────────────────────────────────────────────────────────────────────────────────+
|                       SDC303 ACTUATOR DRIVER BOARD (ON MOTOR)                     |
|                                                                                   |
|  1. Evaluates Impedance Law: τ_cmd = Kp*(p_cmd - θ) + Kd*(v_cmd - ω) + Tff        |
|  2. Converts to Quadrature Current: i_q = τ_cmd / KT_GR (KT_GR = 2.47 N·m/A)      |
|  3. Regulates Phase Currents via FOC at 20 kHz (using armature R & L properties)   |
+───────────────────────────────────────────────────────────────────────────────────+
                                         │  3-Phase PWM Switching
                                         ▼
+───────────────────────────────────────────────────────────────────────────────────+
|                      PHYSICAL ACTUATOR & LEVER RIG (PLANT)                        |
|  Planetary Gearhead (9:1) ──> Output Shaft ──> Lever Arm + Bolted Payload Discs   |
+───────────────────────────────────────────────────────────────────────────────────+
```

### Breakdown of Parameters Commanded from the Laptop:

1. **Target & Motion Parameters:**
   * `--pos` ($\theta_{\text{target}}$): The final commanded angular position where the arm must go (e.g., `30.0°`, `90.0°`, `150.0°`).
   * `--vel` ($v_{\text{target}}$): The target final velocity (typically `0.0 deg/s` to bring the actuator to a stable rest).
   * `--speed` ($v_{\text{speed}}$): The trajectory speed limit ($\text{deg/s}$). Governs how fast the laptop's internal trajectory generator ramps the intermediate setpoint toward `--pos`. If set to `0.0`, an instantaneous Heaviside step is commanded.
2. **Dynamic Feedback & Feedforward Gains:**
   * `--kp` ($K_p$): Proportional stiffness ($\text{N}\cdot\text{m/rad}$). Acts as an electronic spring pulling the motor toward the setpoint.
   * `--kd` ($K_d$): Derivative damping ($\text{N}\cdot\text{m}\cdot\text{s/rad}$). Acts as an electronic shock absorber resisting rapid motion and preventing overshoot oscillations.
   * `--tff` ($T_{ff}$): Feedforward torque ($\text{N}\cdot\text{m}$). An open-loop torque commanded directly to balance gravity before position error develops.
3. **Safety & Leash Budget:**
   * `--budget`: Software torque leash budget ($\text{N}\cdot\text{m}$). The laptop uses this to dynamically clamp how far the commanded position $p_{\text{cmd}}$ can lead ahead of the motor's actual position $\theta_{\text{meas}}$:
     $$\Delta\theta_{\max} = \frac{\text{Budget}}{K_p}$$
     This prevents aggressive current spikes and violent acceleration on large step moves.
4. **State Machine & Test Execution Parameters:**
   * `--duration`: Total test run duration (seconds). Once elapsed, the script records telemetry and triggers the home/shutdown routine.
   * `--hold`: Settling verification hold delay (seconds). The duration the laptop holds the arm stationary at the target angle before returning or ending the test.
   * `--tol`: In-position tolerance window (degrees). The error band used by the laptop to determine when the actuator has officially "arrived" at the target.

---

## 2. What Parameters Can We Control Through the Available Driver Circuitry?

The driver circuitry on the motor is the **Steadywin SDC303 inverter board**. It contains an STM32 microcontroller running Field Oriented Control (FOC) at **$20\text{ kHz}$**, a 3-phase MOSFET bridge, current shunt amplifiers, and an on-axis magnetic encoder.

### What the Driver Circuitry Directly Controls:
1. **Quadrature Current ($i_q$) & Direct Axis Flux ($i_d$):**
   * The driver regulates the torque-producing quadrature current $i_q$ via high-frequency PWM voltage switching. Output torque is directly proportional to $i_q$:
     $$\tau_{\text{motor}} = KT_{GR} \cdot i_q \quad (\text{where } KT_{GR} = 2.47\text{ N}\cdot\text{m/A})$$
   * Direct-axis flux current ($i_d$) is regulated strictly to $0\text{ A}$ to maximize torque efficiency per Ampere.
2. **High-Rate Impedance Law Execution:**
   * The driver receives the laptop's packet `(p_cmd, v_cmd, Kp, Kd, Tff)` every $21.3\text{ ms}$ over CAN-FD and evaluates the compliance equation internally at high frequency:
     $$\tau_{\text{target}} = K_p (p_{\text{cmd}} - \theta_{\text{encoder}}) + K_d (v_{\text{cmd}} - \omega_{\text{encoder}}) + T_{ff}$$
3. **Phase Current Clamping:**
   * The hardware current ceiling ($18.0\text{ A} \to 44.46\text{ N}\cdot\text{m}$) prevents MOSFET thermal failure and winding demagnetization.

### What the Driver Circuitry CANNOT Control (Hardware Boundaries):
* **Direct Instantaneous Acceleration:** Governed by Newton's second law ($\ddot{\theta} = \frac{\tau_{\text{net}}}{J_{\text{tot}}}$).
* **Electrical Inductive Rise Time:** Winding inductance ($L$) and armature resistance ($R$) set an unavoidable electrical lag ($\tau_{\text{lag}} = L/R \approx 2.0\text{ ms}$).
* **CAN Transport Latency:** Packets cannot travel from the laptop across the physical USB-CAN adapter faster than the communication frame interval ($46.9\text{ Hz} \approx 21.3\text{ ms}$).
* **Mechanical Transmission Friction & Backlash:** The 9:1 planetary gearbox possesses physical breakaway stiction ($\approx 0.54\text{ N}\cdot\text{m}$), Coulomb sliding friction ($\approx 0.37\text{ N}\cdot\text{m}$), and gear tooth deadband backlash ($\pm 0.08^\circ$).

---

## 3. Motor Parameters: Selected in Digital Twin vs. Excluded

The digital twin ([`model2_actuator_simulation.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/actuator_sdk_share/scripts/model2_actuator_simulation.py)) models the core electromechanical motor and plant parameters that govern motion dynamics.

```
                      +---------------------------------------+
                      |       ACTUATOR MOTOR PARAMETERS       |
                      +---------------------------------------+
                                          |
                +-------------------------+-------------------------+
                |                                                   |
                v                                                   v
   [ SELECTED MOTOR PARAMETERS ]                       [ EXCLUDED / PARASITIC TERMS ]
* Armature electrical lag: tau_lag = L/R (2.0 ms)   * Armature winding thermal resistance drift (ΔR(T))
* Motor torque constant: Kt & gear ratio N (KT_GR)  * Nonlinear iron core magnetic flux saturation
* Reflected rotor inertia: J_rotor = 0.0254 kg·m²   * Stator core eddy current & hysteresis losses
* Breakaway static stiction: tau_s(mp)              * High-frequency gear tooth mesh elasticity
* Coulomb sliding friction: tau_c(mp)               * 20 kHz PWM inverter switching voltage ripple
* Viscous damping coefficient: B_v                  * Microscopic cogging torque harmonics (< 0.08 N·m)
* External payload & lever inertia: J_load(mp)      * Encoder phase quantization noise (< 0.02°)
* Gravitational moment: G(mp) & offset θ_0          * Brush/commutator dynamics (brushless BLDC)
```

### Detailed Breakdown of Selected Motor Parameters:
1. **Armature Electrical Time Constant ($\tau_{\text{lag}} = L / R \approx 2.0\text{ ms}$):**
   * Captures the lag between commanding a target current and the actual stator coil current reaching that level due to phase inductance $L$ and phase resistance $R$.
2. **Torque Constant & Gear Ratio ($KT_{GR} = K_t \cdot N = 2.47\text{ N}\cdot\text{m/A}$):**
   * Relates inverter quadrature current $i_q$ to actual joint mechanical torque across the $9:1$ single-stage planetary gearhead.
3. **Reflected Rotor Inertia ($J_{\text{rotor}} = 0.0254\text{ kg}\cdot\text{m}^2$):**
   * Reflected kinetic inertia of the brushless motor rotor magnets and planetary sun/planet gear cluster measured at the joint output shaft.
4. **Tribological Friction Parameters ($\tau_s, \tau_c, B_v$):**
   * Breakaway static stiction ($\tau_s$), Coulomb dry sliding friction ($\tau_c$), and viscous damping ($B_v$) within the planetary gear teeth, needle bearings, and output shaft seals.
5. **Multi-Body Rig Geometry & Inertia ($J_{\text{load}}, G(m_p), \theta_0$):**
   * Reflected inertia and gravitational overturning moment of the attached aluminum lever arm and bolted steel mass discs.

### Why Exclude Those Specific Parasitic Terms?
1. **Armature Thermal Resistance Drift ($\Delta R(T)$):**
   * Copper winding resistance increases with temperature over 15–30 minutes of continuous duty. Benchmark moves occur over 1 to 8 seconds, making thermal resistance changes negligible during individual moves.
2. **Magnetic Flux Saturation:**
   * The stator core operates within its linear magnetic B-H regime below the $18\text{ A}$ phase current hardware limit, making $KT_{GR}$ strictly constant.
3. **Stator Core Iron Losses (Eddy Currents & Hysteresis):**
   * At joint speeds below $1.0\text{ rad/s}$ ($9.0\text{ rad/s}$ rotor speed), electrical excitation frequency is low ($<25\text{ Hz}$ electrical), making core losses $<0.05\text{ W}$.
4. **Gear Tooth Mesh Compliance ($K_{\text{gear}} > 1200\text{ N}\cdot\text{m/rad}$):**
   * Planetary gearhead tooth flex introduces $<0.7^\circ$ deflection under full $15\text{ N}\cdot\text{m}$ load, which is absorbed by the closed-loop output shaft encoder.
5. **Inverter $20\text{ kHz}$ PWM Switching Ripple:**
   * High-frequency switching noise is filtered out completely by rotor mechanical inertia ($f_{\text{cutoff}} < 15\text{ Hz}$).

---

## 4. How Motor Parameters Help Characterize the Actuator

Physical motor parameters define the fundamental electromechanical operating envelope of the actuator:

```
[ Electrical Properties ]            [ Electromechanical Coupling ]          [ Mechanical / Tribology ]
Armature Resistance (R)   ──┐                                       ┌──> Rotor Inertia (J_rotor)
Armature Inductance (L)   ──┴──> Torque Constant: KT_GR = Kt * N   ──┼──> Stiction & Coulomb (tau_s, tau_c)
Electrical Lag: tau = L/R                                           └──> Viscous Damping (B_v)
```

1. **Armature Parameters ($R, L, \tau_{\text{lag}} = L/R$):**
   * **Characterize Electrical Bandwidth:** Winding inductance and resistance determine how fast phase current can ramp up ($di/dt = (V_{\text{bus}} - e) / L$). This sets the maximum frequency at which the motor can change torque without phase lag.
2. **Torque Constant & Back-EMF ($K_t, K_e, KT_{GR}$):**
   * **Characterize Force Generation & Top Speed:** $KT_{GR}$ defines the torque yield per Ampere. Its dual, the back-EMF constant $K_e$, defines the counter-voltage generated as the rotor spins, establishing the theoretical speed ceiling for a given bus voltage ($24\text{V}$).
3. **Reflected Rotor Inertia ($J_{\text{rotor}}$) & Gear Ratio ($N$):**
   * **Characterize Acceleration Capability:** Because rotor inertia is amplified by the square of the gear ratio ($J_{\text{reflected}} = J_{\text{rotor}} \cdot N^2$), it determines the baseline torque consumed solely to accelerate the motor's internal magnets and gears, even with zero external payload.
4. **Tribological Parameters ($\tau_s, \tau_c, B_v$):**
   * **Characterize Mechanical Deadband & Efficiency:** Breakaway stiction ($\tau_s$) dictates the minimum torque threshold below which the motor remains locked (deadband). Coulomb friction ($\tau_c$) determines energy loss during steady sliding, while viscous damping ($B_v$) dictates velocity-dependent drag.
5. **Electromechanical Time Constant ($\tau_m = \frac{R \cdot J_{\text{tot}}}{K_t \cdot K_e}$):**
   * **Characterizes System Response Time:** Combines electrical resistance, magnetic coupling, and mechanical inertia into a single unified figure of merit representing how quickly the actuator accelerates to steady-state velocity when voltage is applied.

---

## 5. Mathematical Modeling of the Digital Twin (RK4): Mapped to Motor Parameters

The digital twin uses **4th-Order Runge-Kutta (RK4)** numerical integration with a fixed timestep ($dt = 1.0\text{ ms}$).

### Why RK4 Instead of Simple Euler Integration?
Simple Euler integration ($x_{t+1} = x_t + \dot{x} \cdot dt$) assumes acceleration is constant across the millisecond. In a stiff system ($K_p = 45\text{--}120\text{ N}\cdot\text{m/rad}$) with nonlinear friction thresholds, Euler integration injects artificial numerical energy that causes the simulation to oscillate or diverge. RK4 samples **four sub-step dynamical derivative slopes** ($k_1, k_2, k_3, k_4$) per timestep to compute an energy-conserving weighted average.

### State Space Formulation
The dynamic state vector is:
$$\mathbf{x}(t) = \begin{bmatrix} \theta(t) \\ \omega(t) \\ \tau_{\text{act}}(t) \end{bmatrix} = \begin{bmatrix} \text{Joint Position (rad)} \\ \text{Angular Velocity (rad/s)} \\ \text{Actual Shaft Output Torque (N}\cdot\text{m)} \end{bmatrix}$$

### How Motor Parameters Map into the ODE Equations:

$$\begin{aligned}
\frac{d\theta}{dt} &= \omega \\
\frac{d\omega}{dt} &= \frac{\tau_{\text{act}} - \tau_{\text{grav}}(\theta) - \tau_{\text{bias}} - \tau_{\text{fric}}(\omega)}{J_{\text{tot}}(m_p)} \\
\frac{d\tau_{\text{act}}}{dt} &= \frac{\tau_{\text{cmd}} - \tau_{\text{act}}}{\tau_{\text{lag}}}
\end{aligned}$$

| Motor Parameter | Value / Equation | Exact Mapping in RK4 Derivative Function (`plant_ode`) |
| :--- | :--- | :--- |
| **Armature Electrical Lag** | $\tau_{\text{lag}} = L/R \approx 2.0\text{ ms}$ | **Electrical State Derivative:** Governs $\frac{d\tau_{\text{act}}}{dt} = \frac{\tau_{\text{cmd}} - \tau_{\text{act}}}{\tau_{\text{lag}}}$, modeling finite stator current rise time. |
| **Torque Constant & Gear Ratio** | $KT_{GR} = K_t \cdot N = 2.47\text{ N}\cdot\text{m/A}$ | **Current-to-Torque Scaling:** Translates commanded driver current to shaft torque $\tau_{\text{cmd}} = i_q \cdot KT_{GR}$, clamped to inverter limits $[-44.46, +44.46]\text{ N}\cdot\text{m}$. |
| **Total Reflected Inertia** | $J_{\text{tot}} = J_{\text{rotor}} + J_{\text{lever}} + m_p R_p^2$ | **Acceleration Divisor:** Divides total net torque to determine angular acceleration $\frac{d\omega}{dt} = \frac{\tau_{\text{net}}}{J_{\text{tot}}}$. |
| **Breakaway Stiction** | $\tau_s(m_p) = 0.540 - 0.001489 m_p + 0.003186 m_p^2$ | **Tribological Resistance:** Establishes peak static resisting torque in Stribeck curve at near-zero velocity. |
| **Coulomb Sliding Friction** | $\tau_c(m_p) = 0.370 + 0.013430 m_p + 0.002521 m_p^2$ | **Dynamic Sliding Friction:** Kinetic sliding friction opposing motion direction: $\tau_{\text{fric}} \approx \tau_c \cdot \text{tanh}(\omega / 0.02)$. |
| **Viscous Damping** | $B_v = 0.000\text{ N}\cdot\text{m}\cdot\text{s/rad}$ | **Velocity Drag:** Viscous damping term $B_v \cdot \omega$ (evaluated as negligible in system identification). |
| **Mechanical Seal Bias** | $\tau_{\text{bias}}(m_p) = 0.080 + 0.122 m_p - 0.0088 m_p^2$ | **Static Tension Offset:** Asymmetric bearing seal and harness tension bias subtracted from net driving torque. |
| **Gravity Overturning Moment** | $G(m_p) = (m_{\text{arm}} r_{\text{com}} + m_p R_p) \cdot g$ | **Potential Force Field:** Angle-dependent load torque $\tau_{\text{grav}} = G(m_p) \sin(\theta - 6.76^\circ)$. |

---

## 6. How Accurate is the Digital Twin Compared to the Real Motor?

The digital twin was benchmarked against **26 physical hardware log runs** across all three operational tiers:

```
========================================================================================
                      QUANTITATIVE DIGITAL TWIN ACCURACY BENCHMARK
========================================================================================
 Evaluation Tier          Samples (N)   Rise Time (tr)   Overshoot (OS)   Settling Time (ts)   Final Pos (θf)
────────────────────────────────────────────────────────────────────────────────────────
 Tier 1: Pure PD               4           0.1347 s          2.411 %           0.7576 s            4.407°
 Tier 2: Feedforward Step      8           0.8421 s          2.115 %           0.5651 s            1.690°
 Tier 3: Leashed Tracking     14           0.6602 s          0.999 %           0.4977 s            1.532°
────────────────────────────────────────────────────────────────────────────────────────
 OVERALL COMBINED             26           0.6750 s          1.675 %           0.5656 s            2.265°
========================================================================================
```

* **Static Equilibrium Holding Torque:** Matches real hardware to within **$<0.05\text{ N}\cdot\text{m}$** (Real: $7.89\text{ N}\cdot\text{m}$ vs Sim: $7.89\text{ N}\cdot\text{m}$ at $90^\circ$ for 2.75 kg; Real: $14.34\text{ N}\cdot\text{m}$ vs Sim: $14.34\text{ N}\cdot\text{m}$ for 5.25 kg).
* **Tier 3 Standard Tracking:** Final resting position RMSE is **$1.53^\circ$**, and settling time RMSE is **$<0.50\text{ s}$**.

---

## 7. How the Digital Twin Helps in Optimizing Control Parameters

Before deploying commands to the physical motor from your laptop, the digital twin serves as a virtual testing environment:

1. **Risk-Free Gain Sweeps:**
   * Testing an aggressive gain combination (e.g., $K_p = 80$, $K_d = 0.5$ on a 5.25 kg load) on real hardware can induce violent oscillations, strip planetary gear teeth, or trigger inverter overcurrent faults. In simulation, this can be tested safely.
2. **Automated Multi-Objective Optimization (Pareto Fronts):**
   * Instead of manual trial-and-error, an optimizer can evaluate thousands of candidate parameter sets `(kp, kd, budget, tff)` to identify the optimal configuration that minimizes settling time while keeping overshoot $<2\%$ and phase currents within thermal bounds.
3. **Isolating Physical Bottlenecks:**
   * If a real-world move behaves unexpectedly (e.g., slewing slower than expected), the twin lets you isolate individual physical factors (CAN transport delay, velocity feedforward, stiction, or software leash clamping) by toggling parameters one at a time.

---

## 8. Control Optimization Strategies: Comparative Analysis

```
                              CONTROL STRATEGIES FOR ACTUATION
                                              │
         ┌────────────────────────────────────┼────────────────────────────────────┐
         ▼                                    ▼                                    ▼
 [ STRATEGY 1: CTC ]             [ STRATEGY 2: SP-ADRC ]               [ STRATEGY 3: RESIDUAL ML ]
 Classical Model-Based           Smith-Predictor Active Disturbance    Physics Model + Neural Net
 Inverse Dynamics                Rejection Control (LESO + Smith)      Learned Corrections
```

---

### Strategy 1: Computed Torque Control (CTC / Inverse Dynamics Feedforward)

* **Architecture:** Uses a rigid-body model of the rig to pre-calculate nominal torques from the laptop:
  $$T_{ff}(t) = J(\theta)\ddot{\theta}_{\text{des}} + G(\theta) + \tau_{\text{fric}}(\dot{\theta}_{\text{des}})$$
  The closed-loop PD terms only need to reject residual errors.
* **Pros:** Simple, computationally lightweight, deterministic, and removes 80–90% of steady-state droop under gravity.
* **Cons:** Highly sensitive to parameter mismatch. If the payload mass or arm center-of-mass is misidentified, steady-state position offsets persist.

---

### Strategy 2: Active Disturbance Rejection Control with Smith Predictor (SP-ADRC)

> **Key Architectural Insight:** You are 100% correct—this is formally **Active Disturbance Rejection Control (ADRC)**, specifically **Smith-Predictor Active Disturbance Rejection Control (SP-ADRC)** as implemented in our codebase ([`sp_adrc_controller.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/actuator_sdk_share/scripts/sp_adrc_controller.py)). 
> 
> ADRC inherently uses a disturbance observer (the **Extended State Observer / ESO**), but goes further: it treats all unmodeled plant dynamics, mass variations, friction, and external forces as a single unified **"Total Disturbance" ($f(t)$)** and rejects it in real time. When deployed over CAN-FD, network latency ($\tau_d \approx 2\text{--}21\text{ ms}$) can cause high-gain observers ($\omega_o = 65\text{ rad/s}$) to ring; adding a **Smith Predictor** restores $+28^\circ$ of phase margin, forming the complete **SP-ADRC** architecture.

```
                   SMITH-PREDICTOR ACTIVE DISTURBANCE REJECTION CONTROL (SP-ADRC)
                   ┌───────────────────────────────────────────────────────────┐
                   │                                                           │
                   │     +--------------------+       Predicted State          │
  Desired Goal ───>│(+)─>| Linear PD Law (u0) |───────────────┬───────────────>│──[Torque Cmd]──> [ CAN-FD Delay ] ──> [ Actuator ]
                   │ ▲   | (Kp = ωc², Kd = 2ωc|               │                │                                          │
                   │ │   +--------------------+               ▼                │                                          │
                   │ │                            +-----------------------+    │                                          │
                   │ └──[Cancel Disturbance: z3]──| Extended State Obs    |<───┤                                          │
                   │                              | (3rd-Order Discrete   |    │                                          │
                   │                              |  LESO Engine: β1,β2,β3)    │                                          │
                   │                              +-----------------------+    │                                          │
                   │                                          ▲                │                                          │
                   │                                          │                │                                          │
                   │     +--------------------+               │                │                                          │
                   │     |  Smith Predictor   |───────────────┘                │                                          │
                   │     |  (Forward Model)   |<───────────────────────────────┤                                          │
                   │     +--------------------+                                │                                          │
                   └───────────────────────────────────▲───────────────────────┘
                                                       │ Delayed Measurements (21.3 ms)
                                                       └───────────────────────────
```

* **How It Works (from `actuator_sdk_share/scripts/sp_adrc_controller.py`):**
  1. **Smith State Predictor:** Projects joint position and velocity forward across the CAN transport delay ($\tau_d = 2\text{--}21\text{ ms}$) using the nominal input gain $b_0$:
     $$q_{\text{pred}}(t + \tau_d) = q_{\text{meas}}(t) + v_{\text{meas}}(t)\tau_d + \frac{1}{2} b_0 u_{\text{cmd}} \tau_d^2$$
  2. **3rd-Order Extended State Observer (ESO):** Estimates three states simultaneously without noisy acceleration derivatives:
     * $z_1 \to$ Filtered joint angle (rad)
     * $z_2 \to$ Filtered joint velocity (rad/s)
     * $z_3 \to$ **Total Disturbance acceleration** $f(t)$ ($\text{rad/s}^2$), which absorbs payload gravity errors, gear stiction, and external forces.
     Gains are parameterized by Gao's observer bandwidth $\omega_o = 65\text{ rad/s}$:
     $$\beta_1 = 3\omega_o, \quad \beta_2 = 3\omega_o^2, \quad \beta_3 = \omega_o^3$$
  3. **Virtual Control Law & Total Disturbance Rejection:**
     $$u_0 = K_p (r - z_1) + K_d (\dot{r} - z_2) \quad (\text{with } K_p = \omega_c^2, K_d = 2\omega_c, \omega_c = 18\text{ rad/s})$$
     $$\tau_{\text{cmd}} = \frac{u_0 - z_3}{b_0}$$
     By subtracting $z_3$, the real physical system is dynamically linearized into an ideal double-integrator plant ($\ddot{\theta} \approx u_0$).
* **Pros:**
  * **Payload-Agnostic:** Maintains identical sub-degree accuracy ($0.18^\circ$ error) across $0\text{ kg}$ to $7.0\text{ kg}$ without retuning gains or measuring mass.
  * **Eliminates Transport Lag:** The Smith Predictor restores stability and prevents limit cycles over CAN-FD.
  * **Fast & Deterministic:** Requires only simple discrete integrator updates ($<25\ \mu\text{s}$ execution time on standard STM32 / MCU hardware).
* **Cons:**
  * Requires tuning nominal input gain $b_0 \approx 1 / \sqrt{J_{\min} J_{\max}}$ and observer bandwidth $\omega_o$.
  * Extreme high-frequency sensor noise can enter the loop if observer bandwidth $\omega_o$ is set excessively high.

---

### Strategy 3: Hybrid Residual Learning (Physics Nominal Model + ML Residual)

* **Architecture:** Uses deterministic physics (CTC) for ~90% of baseline dynamics, while a machine learning model (e.g., Neural Network or Gaussian Process) learns the remaining ~10% non-linear residual:
  $$\tau_{\text{cmd}} = \tau_{\text{physics}}(\theta, \dot{\theta}, \ddot{\theta}) + \mathcal{ML}_{\text{residual}}(\theta, \dot{\theta}, \text{temp})$$
* **Pros:** Capable of fitting complex, hard-to-model phenomena like cable harness pull, temperature-dependent grease shear, and gear tooth manufacturing variations.
* **Cons:** **Non-deterministic.** Machine learning outputs can be unpredictable outside their training distribution, presenting safety risks in robotics. Requires extensive data collection and cannot easily run inside low-power microcontrollers.

---

### Summary Comparison Table of Optimization Strategies

| Metric / Dimension | Strategy 1: Classical CTC | Strategy 2: Active Disturbance Rejection (SP-ADRC) | Strategy 3: Hybrid Residual ML |
| :--- | :--- | :--- | :--- |
| **Primary Mechanism** | Static inverse-dynamics model | Dynamic disturbance estimation + transport latency compensation | Deep neural network or Gaussian Process residual regression |
| **Adaptability to Load Variations** | Low (requires explicit mass update) | **High (observer cancels mass & payload changes dynamically)** | Moderate (interpolates within training datasets) |
| **Latency Tolerance** | Poor (phase lag degrades high-gain stability) | **High (Smith predictor eliminates 21.3 ms transport lag)** | Poor (offline training does not compensate for runtime phase lag) |
| **Computational Footprint** | Extremely low ($<5\ \mu\text{s}$) | **Very low ($<25\ \mu\text{s}$, simple integration on MCU)** | High (matrix operations, requires dedicated inference runtime) |
| **Behavior Outside Nominal Regimes** | Predictable, bounded tracking error | **Guaranteed Lyapunov-stable disturbance attenuation** | Risk of erratic torque outputs outside training distribution |
| **Firmware Deployability** | Direct C implementation on SDC303 | **Direct C implementation on SDC303 / STM32** | Typically requires an edge Linux SBC (e.g., Jetson/Pi) |

---

## 9. Other Optimization Strategies & Why We Chose a Deterministic Approach

### Other Strategies Evaluated:
1. **End-to-End Reinforcement Learning (RL):** Training neural networks in simulation to output raw torques directly from sensor observations.
   * *Why not selected:* Acts as a "black box" without formal stability guarantees. A single dropped CAN frame or out-of-distribution state can lead to torque spikes that risk mechanical damage.
2. **Iterative Learning Control (ILC):** Updates the feedforward command profile iteratively over repeated cycles.
   * *Why not selected:* Effective for repetitive pick-and-place factory operations, but inapplicable to arbitrary, non-repeating trajectory setpoints.
3. **Model-Free Extremum Seeking:** Continually perturbs control gains online to minimize an error cost function.
   * *Why not selected:* Continuous perturbation introduces mechanical chatter, increases gearbox wear, and risks instability under sudden payload changes.

### Why We Chose a Deterministic First-Principles Strategy:
1. **Verifiable Safety:** High-torque actuators ($>15\text{ N}\cdot\text{m}$) pose safety risks to both users and machinery. Deterministic, physics-based controllers offer provable stability boundaries via Lyapunov criteria.
2. **Generalization Across Payloads:** The first-principles torque relationship:
   $$G(m_p) = (m_{\text{arm}} r_{\text{com}} + m_p R_p) \cdot g$$
   remains valid across arbitrary payload masses ($1.0\text{ kg}$, $3.2\text{ kg}$, $5.25\text{ kg}$) without requiring model retraining.
3. **Execution on Embedded Hardware:** Deterministic equations evaluate in microseconds on standard microcontrollers without requiring GPU coprocessors.
4. **Engineering Traceability:** Every term maps directly to physical parameters (rotor inertia, payload radius, friction coefficient). Anomalous behavior can be diagnosed and resolved directly from telemetry.

---

### Reference Implementation Files
* **Digital Twin Implementation:** [`actuator_sdk_share/scripts/model2_actuator_simulation.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/actuator_sdk_share/scripts/model2_actuator_simulation.py)
* **Predictive Observer Suite:** [`actuator_sdk_share/scripts/advanced_robust_digital_twin.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/actuator_sdk_share/scripts/advanced_robust_digital_twin.py)
* **Host Control & Leash Implementation:** [`actuator_sdk_share/applications/joitctrl.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/actuator_sdk_share/applications/joitctrl.py)
* **CAN Protocol Codec:** [`actuator_sdk_share/sdk/python/src/actuator_sdk/codec.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/actuator_sdk_share/sdk/python/src/actuator_sdk/codec.py)
* **Evaluation Benchmark Report:** [`evaluating the digital twin.pdf`](file:///home/pranit/Documents/actuator_sdk_can_fd/evaluating%20the%20digital%20twin.pdf)
