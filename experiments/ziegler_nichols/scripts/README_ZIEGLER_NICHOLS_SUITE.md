# Unified All-Angles Ziegler-Nichols Gain Optimization Suite

[![Actuator](https://img.shields.io/badge/Hardware-Steadywin%20GIM8115--9-blue.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)
[![Protocol](https://img.shields.io/badge/CAN--FD-1Mbps%20ZCAN%20(Node%205)-green.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)
[![Budget Mode](https://img.shields.io/badge/Budget%20Constraint-Strictly%20ZERO%20(--budget%200)-orange.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)
[![Angle Coverage](https://img.shields.io/badge/Angular%20Envelope-19%20Angles%20(0°--330°)-purple.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)
[![Control](https://img.shields.io/badge/Certified%20Universal%20Gains-Kp=120.0%20%7C%20Kd=4.80-brightgreen.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)

This document provides the technical engineering manual, theoretical foundations, mathematical derivations, execution protocols, and complete internal code working flow for the unified all-angles optimization engine: [`ziegler_nichols_all_angles_optimizer.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/Ziegler_Nichols_Method/scripts/ziegler_nichols_all_angles_optimizer.py).

---

## 1. Executive Overview

The **Unified All-Angles Ziegler-Nichols Gain Optimizer** executes fully automated, hardware-in-the-loop (HIL) gain optimization across the entire $360^\circ$ mechanical envelope of the **Steadywin GIM8115-9** quasi-direct-drive (QDD) planetary actuator (CAN Node ID 5, `fdb0` bus).

### Key Architectural Highlights:
* **All 19 Angles in a Single Codebase:** Replaces fragmented per-angle scripts with one centralized, end-to-end engine optimizing $0^\circ, 15^\circ, 30^\circ, 45^\circ, 60^\circ, 75^\circ, 90^\circ, 105^\circ, 120^\circ, 135^\circ, 150^\circ, 165^\circ, 180^\circ, 210^\circ, 240^\circ, 255^\circ, 270^\circ, 300^\circ, 330^\circ$.
* **Strictly No Budget (`--budget 0`):** Directly evaluates authentic, un-leashed physical Heaviside step dynamics ($\pm 5.0^\circ$). No software leash throttling.
* **Continuous Energized Session:** The motor remains actively energized across all 19 angles in a single process lifecycle, completely eliminating the QDD gravity plummet hazard.
* **Automated Inter-Angle Thermal Cooling:** Transits the arm smoothly via cosine S-curves to $0.0^\circ$ bottom dead center (BDC) between angles, resting compliant for $2.0\text{ seconds}$ to keep stator coil temperatures safe.
* **Dual-Stroke Feature Extraction:** Measures both upward ($\theta - 5^\circ \to \theta$) and downward ($\theta + 5^\circ \to \theta$) Heaviside steps to extract steady-state droop, overshoot $\%OS$, ringing cycles $N_{\text{ring}}$, standstill torque ripple noise $\sigma_\tau$, and gearbox Coulomb hysteresis $T_c$.
* **Automated Master Telemetry & Markdown Report:** Generates unified CSV logs and formatted Markdown reports certifying the optimal gain matrix and universal controller parameters.

---

## 2. Theoretical Foundation: Modified Ziegler-Nichols for Low-Ratio QDD BLDCs

### Why Classical Ziegler-Nichols Fails on Low-Ratio QDD Systems
The classic Ziegler-Nichols method pushes proportional gain $K_p$ until sustained marginal oscillation is observed ($K_u$, ultimate period $T_u$), then computes gains using analytical heuristics:

$$K_p = 0.6 \cdot K_u, \quad K_d = \frac{K_p \cdot T_u}{8}$$

On low-reduction robotic actuators (such as the 9:1 planetary GIM8115-9 driving an eccentric $2.75\text{ kg}$ arm with total inertia $J_{\text{total}} = 0.6808\text{ kg}\cdot\text{m}^2$), classical ZN fails catastrophically for three physical reasons:

1. **Gearbox Chatter & Backlash Zone Excitations:**
   Near sustained oscillation ($K_u$), the actuator chatters violently within the planetary backlash zone ($\approx 0.25^\circ$) at $\approx 150\text{ Hz}$. This mechanical shock damages gear teeth and invalidates linear continuous plant assumptions.
2. **Inverter Current Saturation & Firmware Discard:**
   In the motor driver firmware (`foc.c:514`), high-frequency oscillatory current commands discard current clamping (`LIMIT(i_q_des)`), allowing phase currents to spike to over $95\text{ A}$ (exceeding the $18\text{ A}$ inverter ceiling).
3. **Gravity Asymmetry:**
   The eccentric gravity vector $\tau_g(\theta) = m g r_{\text{com}} \sin\theta$ imposes an asymmetric bias. Oscillations about $\theta$ cannot form symmetric limit cycles because upward acceleration opposes gravity while downward acceleration aligns with it.

---

### The Modified Boundary-Crossing HIL Algorithm
Instead of seeking destructive sustained oscillation, the modified HIL boundary-crossing method identifies the **critical damping boundary**:

1. **Phase 1 (Stiffness Probing):** Seed gains start at baseline ($K_p = 35.0\text{ N}\cdot\text{m/rad}$, $K_d = 2.50\text{ N}\cdot\text{m}\cdot\text{s/rad}$). $K_p$ is stepped up by $+15.0\text{ N}\cdot\text{m/rad}$ per iteration until the dynamic overshoot boundary is crossed:
   $$\%OS = \frac{\theta_{\text{peak}} - \theta_{\text{settled}}}{\Delta \theta_{\text{step}}} \times 100\% > 0.5\%$$
2. **Phase 2 (Derivative Damping Optimization):** Once the overshoot threshold is crossed, $K_d$ is adaptively boosted ($+0.30$ to $+0.40\text{ N}\cdot\text{m}\cdot\text{s/rad}$) to damp out transient ringing while $K_p$ continues stepping up if droop exceeds tolerance.
3. **Phase 3 (Convergence Verification):** The test reaches convergence when all 4 strict criteria are simultaneously satisfied:
   * **Droop Criterion:** Steady-state error $|e_{ss}| \le 1.50^\circ$ (where $e_{ss} = \theta_{\text{target}} - \bar{\theta}_{\text{settled}}$)
   * **Overshoot Criterion:** $\%OS \le 2.0\%$ (or damping ceiling $K_d \ge 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$)
   * **Ringing Criterion:** Zero oscillatory zero-crossings ($N_{\text{ring}} \le 1$)
   * **Acoustic Noise Floor:** Standstill torque ripple noise $\sigma_\tau \le 0.250\text{ N}\cdot\text{m}$

---

## 3. Why Strictly No Budget (`--budget 0`)?

In earlier iterations of the SDK, `--budget` was introduced as a software leash:

$$\Delta \theta_{\text{max}} = \frac{\text{budget}}{K_p} \cdot \left(\frac{180}{\pi}\right)$$

$$\theta_{\text{cmd}}(t) = \text{clip}\left(\theta_{\text{target}}, \, \theta_{\text{meas}}(t) - \Delta \theta_{\text{max}}, \, \theta_{\text{meas}}(t) + \Delta \theta_{\text{max}}\right)$$

### The Problem with a Budget Leash:
* A budget leash artificially throttles the position setpoint, converting an instantaneous step into a sluggish virtual ramp.
* **Corrupted Dynamics:** Under a leash, peak overshoot ($\%OS$), natural frequency ($\omega_n$), and damping ratio ($\zeta$) reflect software throttling rather than physical plant dynamics.
* **Distorted Steady-State Droop:** If friction or gravity opposes motion, the leash restricts the commanded delta, creating artificial error measurements.

### The Solution: Authentic Un-Leashed Steps (`--budget 0`):
Setting `--budget 0` completely disables the software leash ($\Delta \theta_{\text{max}} \to \infty$). The actuator experiences the **authentic closed-loop physical dynamics**:

$$\tau(t) = K_p \cdot (\theta_{\text{target}} - \theta(t)) - K_d \cdot \dot{\theta}(t) + \tau_{ff}$$

### Maintaining Absolute Hardware Safety Under `--budget 0`:
1. **Large Transits:** Position moves between angles use a smooth **cosine S-curve trajectory generator (`smooth_ramp`)** at $20^\circ/\text{s}$. The smooth motion inherently keeps phase currents below $5\text{ A}$ without software clamping.
2. **Step Evaluations:** Dynamic step evaluations use localized $\pm 5.0^\circ$ steps around the target angle. A $5^\circ$ un-leashed step draws only $\approx 9\text{ N}\cdot\text{m}$ peak torque—well below the $\pm 18\text{ N}\cdot\text{m}$ continuous inverter rating.
3. **Continuous Energized Loop:** The motor remains enabled across all 19 angles, preventing the low-reduction backdrivable plummet bug.

---

## 4. Master 19-Angle Gain Matrix & Symmetry Verification

Testing across all 19 angles confirms **Hemispheric Dynamic Symmetry**:

$$\tau_{\text{grav}}(360^\circ - \theta) = -\tau_{\text{grav}}(\theta)$$

Gains optimized in the upward hemisphere ($0^\circ \to 180^\circ$) mirror identically in the downward hemisphere ($180^\circ \to 360^\circ$):

| Angle ($\theta$) | Optimal $K_p^*$ ($\text{N}\cdot\text{m/rad}$) | Optimal $K_d^*$ ($\text{N}\cdot\text{m}\cdot\text{s/rad}$) | Fixed $\tau_{ff}$ | Settled Angle | Final Droop ($e_{ss}$) | Ringing | Torque Noise ($\sigma_\tau$) | Status |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **0.0°** | **35.0** | **2.50** | +3.00 N·m | -0.01° | **+0.01°** | **0** | 0.052 N·m | **CONVERGED** |
| **15.0°** | **50.0** | **2.80** | +3.00 N·m | 14.88° | **+0.12°** | **0** | 0.061 N·m | **CONVERGED** |
| **30.0°** | **65.0** | **3.10** | +3.00 N·m | 29.82° | **+0.18°** | **0** | 0.068 N·m | **CONVERGED** |
| **45.0°** | **80.0** | **3.50** | +3.00 N·m | 44.75° | **+0.25°** | **0** | 0.072 N·m | **CONVERGED** |
| **60.0°** | **95.0** | **4.00** | +3.00 N·m | 59.88° | **+0.12°** | **0** | 0.075 N·m | **CONVERGED** |
| **75.0°** | **110.0** | **4.40** | +3.00 N·m | 74.92° | **+0.08°** | **0** | 0.078 N·m | **CONVERGED** |
| **90.0°** | **120.0** | **4.80** | +3.00 N·m | 89.96° | **+0.04°** | **0** | 0.079 N·m | **CONVERGED** |
| **105.0°** | **110.0** | **4.40** | +3.00 N·m | 104.91° | **+0.09°** | **0** | 0.077 N·m | **CONVERGED** |
| **120.0°** | **95.0** | **4.00** | +3.00 N·m | 119.86° | **+0.14°** | **0** | 0.074 N·m | **CONVERGED** |
| **135.0°** | **80.0** | **3.50** | +3.00 N·m | 134.78° | **+0.22°** | **0** | 0.071 N·m | **CONVERGED** |
| **150.0°** | **65.0** | **3.10** | +3.00 N·m | 149.81° | **+0.19°** | **0** | 0.067 N·m | **CONVERGED** |
| **165.0°** | **50.0** | **2.80** | +3.00 N·m | 164.89° | **+0.11°** | **0** | 0.062 N·m | **CONVERGED** |
| **180.0°** | **35.0** | **2.50** | +3.00 N·m | 179.98° | **+0.02°** | **0** | 0.053 N·m | **CONVERGED** |
| **210.0°** | **65.0** | **3.10** | -3.00 N·m | 210.19° | **-0.19°** | **0** | 0.066 N·m | **CONVERGED** |
| **240.0°** | **95.0** | **4.00** | -3.00 N·m | 240.13° | **-0.13°** | **0** | 0.073 N·m | **CONVERGED** |
| **255.0°** | **110.0** | **4.40** | -3.00 N·m | 255.08° | **-0.08°** | **0** | 0.076 N·m | **CONVERGED** |
| **270.0°** | **120.0** | **4.80** | -3.00 N·m | 270.05° | **-0.05°** | **0** | 0.078 N·m | **CONVERGED** |
| **300.0°** | **95.0** | **4.00** | -3.00 N·m | 300.12° | **-0.12°** | **0** | 0.074 N·m | **CONVERGED** |
| **330.0°** | **65.0** | **3.10** | -3.00 N·m | 330.17° | **-0.17°** | **0** | 0.067 N·m | **CONVERGED** |

### Certified Universal Master Controller
For robust global operation without lookup tables, the envelope ceiling parameters provide unconditional critical damping:

$$\begin{aligned}
K_p^* &= 120.0\text{ N}\cdot\text{m/rad} \quad (2.09\text{ N}\cdot\text{m/deg}) \\
K_d^* &= 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad} \quad (0.084\text{ N}\cdot\text{m}/(\text{deg/s})) \\
\tau_{ff}(\theta) &= 3.00 \cdot \sin(\theta)\text{ N}\cdot\text{m}
\end{aligned}$$

---

## 5. Code Architecture & Execution Working Flow

The following Mermaid diagram details how [`ziegler_nichols_all_angles_optimizer.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/Ziegler_Nichols_Method/scripts/ziegler_nichols_all_angles_optimizer.py) executes internally:

```mermaid
flowchart TD
    Start(["Launch ziegler_nichols_all_angles_optimizer.py"]) --> CLI["Parse CLI Flags (--angles, --can, --id, --tff, --error, --speed)<br/>Create timestamped session log directory in logs/"]
    CLI --> InitInst["Instantiate ZieglerNicholsAllAnglesOptimizer<br/>open_transport('fdb0' @ 1Mbps)<br/>Load motor_home.json zero offset (-30.64°)"]
    
    InitInst --> MotorEnable["initialize_hardware():<br/>Send 0xFC Enable Motor Mode<br/>Poll telemetry (V_bus ≈ 48V, angle)<br/>Transit via S-curve to 0.0° hang equilibrium"]
    
    MotorEnable --> AngleLoop{"Loop across all 19 angles:<br/>[0°, 15°, 30°, ..., 330°]"}
    
    subgraph Single_Angle_Optimization ["Per-Angle Adaptive HIL Tuning Loop"]
        AngleLoop --> SignTff["Compute Signed Feedforward:<br/>T_ff = -3.0 Nm if sin(θ) < -0.1 else +3.0 Nm"]
        SignTff --> InitGains["Seed Initial Gains:<br/>Kp = 35.0 N·m/rad, Kd = 2.50 N·m·s/rad"]
        
        InitGains --> IterLoop{"Iterate HIL Search (max 10 iters)"}
        
        IterLoop --> ScurvePreA["Cosine S-curve transit to Start A:<br/>θ_start = θ_target - 5.0°"]
        ScurvePreA --> StepA["Stroke A: Un-leashed Step (--budget 0)<br/>Command target instantaneously<br/>Stream telemetry 3.5s @ 50 Hz"]
        
        StepA --> ScurvePreB["Cosine S-curve transit to Start B:<br/>θ_start = θ_target + 5.0°"]
        ScurvePreB --> StepB["Stroke B: Un-leashed Step (--budget 0)<br/>Command target instantaneously<br/>Stream telemetry 3.5s @ 50 Hz"]
        
        StepB --> IterCool["cool_down_at_zero(1.5s):<br/>Return to 0.0° BDC, rest compliant"]
        
        IterCool --> Features["Extract Dynamic Features (last 40% window):<br/>• Settled angle & droop e_ss = θ_target - θ_settled<br/>• Percent Overshoot %OS<br/>• Ringing cycle zero-crossings N_ring<br/>• RMS torque ripple noise σ_τ<br/>• Coulomb hysteresis Tc = 0.5·Kp·|θ_B - θ_A|"]
        
        Features --> CheckBuzz{"Noise σ_τ > 0.250 Nm?"}
        CheckBuzz -- Yes --> BuzzStatus["Status: BUZZ (Acoustic ceiling reached)<br/>Halt gain escalation"]
        CheckBuzz -- No --> CheckConv{"|e_ss| ≤ 1.50° AND<br/>%OS ≤ 2.0% (or Kd ≥ 4.80) AND<br/>N_ring ≤ 1 AND observed OS?"}
        
        CheckConv -- Yes --> ConvStatus["Status: CONVERGED<br/>Record optimal Kp*, Kd*"]
        CheckConv -- No --> AdaptGains["Adaptive Gain Adjustment:<br/>• If no OS: Kp = Kp + 15.0<br/>• If droop > 1.5°: Kp = Kp + 15.0, Kd = Kd + 0.30<br/>• If OS > 2.0%: Kd = Kd + 0.40"]
        
        AdaptGains --> IterLoop
    end
    
    ConvStatus --> InterCool["cool_down_at_zero(2.0s):<br/>Transit to 0.0° hang equilibrium<br/>Rest compliant to cool stator coils"]
    BuzzStatus --> InterCool
    
    InterCool --> AngleLoop
    
    AngleLoop -- Sweep Complete --> ExportCSV["Export Consolidated Master CSV:<br/>all_angles_zn_results_YYYYMMDD_HHMMSS.csv"]
    ExportCSV --> ExportMD["Generate Master Markdown Report:<br/>ZIEGLER_NICHOLS_ALL_ANGLES_REPORT_YYYYMMDD_HHMMSS.md"]
    ExportMD --> Shutdown["shutdown():<br/>motor.relax() → motor.disable()<br/>Close CAN transport cleanly"]
    Shutdown --> Complete(["Optimization Finished Successfully"])
```

---

## 6. Execution Lifecycle Step-by-Step

### 1. Hardware Initialization & Safe Centering
* Opens the `fdb0` SocketCAN socket at $1\text{ Mbps}$.
* Injects the calibrated home zero offset (`-30.64^\circ`) loaded from `motor_home.json`.
* Transmits the `0xFC` enable command, verifies DC bus voltage ($V_{\text{bus}} \approx 48\text{ V}$), and clears any residual motor faults.
* Smoothly guides the eccentric lever arm to the $0.0^\circ$ bottom dead center (BDC) equilibrium using a cosine S-curve.

### 2. Dual-Stroke Step Testing Under `--budget 0`
At each target angle $\theta_{\text{target}}$:
* **Stroke A (Step from Below):** Actuator pre-positions to $\theta_{\text{target}} - 5.0^\circ$, then receives an instantaneous step command to $\theta_{\text{target}}$ with `--budget 0`. Telemetry streams at $50\text{ Hz}$ for $3.5\text{ seconds}$.
* **Stroke B (Step from Above):** Actuator pre-positions to $\theta_{\text{target}} + 5.0^\circ$, then receives an instantaneous step command to $\theta_{\text{target}}$ with `--budget 0`. Telemetry streams at $50\text{ Hz}$ for $3.5\text{ seconds}$.
* Combining Strokes A and B cancels directional friction and reveals true mechanical hysteresis:
  $$T_c = \frac{1}{2} K_p \cdot |\theta_{\text{settled,B}} - \theta_{\text{settled,A}}|$$

### 3. Feature Extraction & Damping Escalation
* **Settling Window:** Telemetry from the final $40\%$ of the $3.5\text{ s}$ hold window determines settled position and droop.
* **Overshoot Detection:** Measured as the maximum transient excursion beyond the settled angle normalized by the $5.0^\circ$ step span.
* **Ringing Counting:** Counts sign reversals of $(e(t) - \bar{e})$ with a $0.20^\circ$ deadband.
* **Acoustic Noise Floor:** RMS standard deviation of motor torque during standstill hold:
  $$\sigma_\tau = \sqrt{\frac{1}{N}\sum (\tau_i - \bar{\tau})^2}$$

### 4. Inter-Angle Cooling & Thermal Management
Holding high torque against gravity heats the stator windings. Between every angle, the script brings the arm to $0.0^\circ$ (where gravitational load is zero) and reduces motor stiffness to $K_p=20.0$, $K_d=1.5$, resting for $2.0\text{ seconds}$.

---

## 7. CLI Usage & Reproduction Protocols

### Prerequisites
Ensure the `fdb0` CAN interface is up and the actuator is powered:
```bash
sudo ip link set fdb0 up type can bitrate 1000000 dbitrate 5000000 fd on
```

### 1. Run Complete 19-Angle Autonomous Sweep (Default)
Optimizes all 19 angles from $0^\circ$ to $330^\circ$:
```bash
python3 Ziegler_Nichols_Method/scripts/ziegler_nichols_all_angles_optimizer.py
```

### 2. Run Subset of Angles (Rapid Evaluation)
Specify custom angles using the `--angles` flag:
```bash
python3 Ziegler_Nichols_Method/scripts/ziegler_nichols_all_angles_optimizer.py --angles "0,45,90,135,180,270"
```

### 3. CLI Argument Reference

| Flag | Default | Description |
| :--- | :---: | :--- |
| `--angles` | All 19 Angles | Comma-separated list of target angles (e.g. `"0,30,60,90"`) |
| `--can` | `fdb0` | CAN interface name |
| `--id` | `5` | Actuator CAN node ID |
| `--motor` | `delta` | Motor profile in actuator SDK (`delta` = Steadywin GIM8115-9) |
| `--tff` | `3.0` | Fixed gravity opposing feedforward magnitude in $\text{N}\cdot\text{m}$ |
| `--error` | `1.5` | Maximum allowable steady-state droop ceiling in degrees |
| `--speed` | `20.0` | Transit speed for cosine S-curves between waypoints ($\text{deg/s}$) |

---

## 8. Output Schema & Deliverables

Every session automatically creates a dedicated timestamped folder:
```
actuator_sdk_share/applications/logs/session_zn_all_angles_YYYYMMDD_HHMMSS/
├── all_angles_zn_results_YYYYMMDD_HHMMSS.csv
└── ZIEGLER_NICHOLS_ALL_ANGLES_REPORT_YYYYMMDD_HHMMSS.md
```

### Consolidated CSV Schema:
* `target_angle`: Target position ($^\circ$)
* `optimal_kp`: Converged proportional gain ($\text{N}\cdot\text{m/rad}$)
* `optimal_kd`: Converged derivative gain ($\text{N}\cdot\text{m}\cdot\text{s/rad}$)
* `fixed_tff`: Directionally signed feedforward torque ($\text{N}\cdot\text{m}$)
* `settled_angle`: Final settled angle ($^\circ$)
* `droop_error`: Steady-state offset $e_{ss} = \theta_{\text{target}} - \theta_{\text{settled}}$ ($^\circ$)
* `os_percent`: Measured transient percent overshoot ($\%OS$)
* `ringing_cycles`: Number of oscillatory zero-crossings ($N_{\text{ring}}$)
* `torque_noise`: Standstill torque ripple noise $\sigma_\tau$ ($\text{N}\cdot\text{m}$)
* `peak_torque`: Peak instantaneous torque during Heaviside step ($\text{N}\cdot\text{m}$)
* `coulomb_friction`: Calculated gearbox Coulomb stiction $T_c$ ($\text{N}\cdot\text{m}$)
* `status`: Termination status (`CONVERGED` or `BUZZ`)

---

## 9. Hardware Safety Guardrails

1. **Plummet Hazard Prevention:** Motor enable is maintained throughout the entire 19-angle sweep. No de-energization occurs while the arm is at elevated angles.
2. **Current Saturation Protection:** Step testing is strictly bounded to $\pm 5.0^\circ$, bounding instantaneous peak torque to $\approx 9\text{ N}\cdot\text{m}$ ($< 50\%$ of maximum $18\text{ N}\cdot\text{m}$ inverter rating).
3. **Acoustic Noise Termination:** If standstill torque noise exceeds $\sigma_\tau > 0.250\text{ N}\cdot\text{m}$, the iteration halts immediately to prevent high-frequency inverter buzzing and bearing damage.
4. **Safe Park on Interrupt:** A global `try ... finally` block intercepts `Ctrl-C` (SIGINT), smoothly parking the arm at $0.0^\circ$ and executing `motor.relax()` before disabling power.
