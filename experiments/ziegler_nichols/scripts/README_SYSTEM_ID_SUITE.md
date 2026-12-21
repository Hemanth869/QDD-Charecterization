# Automated Multi-Payload Electromechanical System Identification Suite

[![Actuator](https://img.shields.io/badge/Hardware-Steadywin%20GIM8115--9-blue.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)
[![Protocol](https://img.shields.io/badge/CAN--FD-1Mbps%20ZCAN%20(Node%205)-green.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)
[![Budget Mode](https://img.shields.io/badge/Budget%20Constraint-Strictly%20ZERO%20(--budget%200)-orange.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)
[![Range Cap](https://img.shields.io/badge/Angular%20Envelope-Strictly%20Capped%200°--180°-red.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)
[![Payloads](https://img.shields.io/badge/Payload%20Sequence-No%20Load%20%E2%86%92%20Lever%20%E2%86%92%202.5kg%20%E2%86%92%205kg-purple.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)
[![Logging](https://img.shields.io/badge/Logging%20Format-100%25%20joitctrl.py%20Compatible-brightgreen.svg)](file:///home/pranit/Documents/actuator_sdk_can_fd)

This document provides the complete engineering manual, mathematical derivations, execution protocols, and internal code working flows for the automated system identification suites:
* **With Feedforward Gravity Compensation:** [`system_id_with_tff.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/Ziegler_Nichols_Method/scripts/system_id_with_tff.py)
* **Without Feedforward (Pure PD Control):** [`system_id_without_tff.py`](file:///home/pranit/Documents/actuator_sdk_can_fd/Ziegler_Nichols_Method/scripts/system_id_without_tff.py)

---

## 1. Executive Summary & Core Changes

The automated electromechanical system identification suite has been modularized into two dedicated testing engines:

| Feature | `system_id_with_tff.py` | `system_id_without_tff.py` |
| :--- | :--- | :--- |
| **Control Policy** | Closed-loop PD + dynamic $\tau_{ff}(\theta) = T_{ff} \cdot \sin\theta$ | Pure closed-loop PD ($\tau_{ff} \equiv 0.0\text{ N}\cdot\text{m}$) |
| **Primary Inputs** | `can_id`, `kp`, `kd`, `tff` | `can_id`, `kp`, `kd` |
| **Gravitational Load** | Active dynamic gravity compensation | Uncompensated; measures natural droop ($e_{ss} \approx \frac{m g r}{K_p}$) |
| **Angular Envelope** | **Strictly Capped in $[0.0^\circ, 180.0^\circ]$** | **Strictly Capped in $[0.0^\circ, 180.0^\circ]$** |
| **Software Budget** | Strictly **`--budget 0`** (Authentic Heaviside steps) | Strictly **`--budget 0`** (Authentic Heaviside steps) |
| **Execution Sequence** | 1. No Load $\to$ 2. With Lever $\to$ 3. 2.5kg $\to$ 4. 5.0kg | 1. No Load $\to$ 2. With Lever $\to$ 3. 2.5kg $\to$ 4. 5.0kg |
| **Telemetry & Logs** | **Identical to `joitctrl.py`** (`_Tee` millisecond timestamps) | **Identical to `joitctrl.py`** (`_Tee` millisecond timestamps) |

---

## 2. Four Sequential Payload Stages (Exact Order of Execution)

Both suites systematically progress through 4 hardware payload stages in strict sequential order:

```
┌─────────────────────────┐     ┌─────────────────────────┐     ┌─────────────────────────┐     ┌─────────────────────────┐
│        STAGE 1          │     │        STAGE 2          │     │        STAGE 3          │     │        STAGE 4          │
│        NO LOAD          │ ──► │       WITH LEVER        │ ──► │      2.5 KG LOAD        │ ──► │       5.0 KG LOAD       │
│  (Bare motor shaft,     │     │ (Lever arm attached,    │     │  (Lever arm + 2.50 kg   │     │  (Lever arm + 5.00 kg   │
│   no lever attached)    │     │  0.0 kg added weight)   │     │      bolted mass)       │     │      bolted mass)       │
└─────────────────────────┘     └─────────────────────────┘     └─────────────────────────┘     └─────────────────────────┘
```

1. **Stage 1: `no_load` (Bare Actuator)**
   - No lever arm mounted to the actuator hub.
   - Measures intrinsic rotor inertia ($J_{\text{rotor}} \approx 0.0018\text{ kg}\cdot\text{m}^2$), bare planetary stiction ($T_s \approx 0.18\text{ N}\cdot\text{m}$), and zero-gravity baseline.
2. **Stage 2: `with_lever` (Lever Arm Only)**
   - Lever arm attached ($m_{\text{arm}} \approx 0.215\text{ kg}$, $r_{\text{com}} \approx 0.16\text{ m}$), $0.0\text{ kg}$ added weight.
   - Isolates lever arm inertia ($J_{\text{lever}} \approx 0.0085\text{ kg}\cdot\text{m}^2$) and low gravity torque ($G_{\text{peak}} \approx 0.34\text{ N}\cdot\text{m}$).
3. **Stage 3: `payload_2.5kg` (2.5 kg Operating Load)**
   - Lever arm + $2.50\text{ kg}$ bolted mass ($m_{\text{total}} \approx 2.715\text{ kg}$, $r_{\text{com}} \approx 0.30\text{ m}$).
   - Characterizes nominal operating inertia ($J_{\text{total}} \approx 0.272\text{ kg}\cdot\text{m}^2$) and peak gravity ($G_{\text{peak}} \approx 7.5\text{ N}\cdot\text{m}$).
4. **Stage 4: `payload_5kg` (5.0 kg Heavy Load)**
   - Lever arm + $5.00\text{ kg}$ bolted mass ($m_{\text{total}} \approx 5.215\text{ kg}$, $r_{\text{com}} \approx 0.31\text{ m}$).
   - Evaluates high-torque boundary conditions ($G_{\text{peak}} \approx 15.5\text{ N}\cdot\text{m}$, drawing near continuous inverter rating).

Between stages, the actuator docks smoothly at $0.0^\circ$ hang equilibrium, executes `motor.relax()` and `motor.disable()`, and presents an interactive prompt for the user to mount the next payload.

---

## 3. Strict $[0.0^\circ, 180.0^\circ]$ Angular Range Capping

All motions, trajectories, and step evaluations are strictly bounded within the upper working hemisphere:

$$\theta_{\text{clamped}} = \max(0.0^\circ, \, \min(180.0^\circ, \, \theta))$$

* **Zero Negative Angle Penetration:** The arm never moves below $0.0^\circ$ (bottom dead center hang equilibrium).
* **Zero Reverse Hemisphere Penetration:** The arm never commands beyond $180.0^\circ$ (top dead center vertical equilibrium).
* **Boundary Safe Steps:**
  - Dynamic step response tests are executed at $90.0^\circ$ (midpoint) between $85.0^\circ \to 90.0^\circ$ and $95.0^\circ \to 90.0^\circ$.
  - Gravity regression waypoints are spaced safely at $30^\circ, 60^\circ, 90^\circ, 120^\circ, 150^\circ$.

---

## 4. Minimal Operational Input Schema

To maximize operational simplicity and eliminate configuration errors, the interface exposes **only the essential operational parameters**:

### For `system_id_with_tff.py`:
* `--id`: CAN Node ID (e.g. `5`)
* `--kp`: Proportional stiffness in $\text{N}\cdot\text{m/rad}$ (e.g. `120.0`)
* `--kd`: Derivative damping in $\text{N}\cdot\text{m}\cdot\text{s/rad}$ (e.g. `4.80`)
* `--tff`: Feedforward gravity compensation magnitude in $\text{N}\cdot\text{m}$ (e.g. `3.00`)

### For `system_id_without_tff.py`:
* `--id`: CAN Node ID (e.g. `5`)
* `--kp`: Proportional stiffness in $\text{N}\cdot\text{m/rad}$ (e.g. `120.0`)
* `--kd`: Derivative damping in $\text{N}\cdot\text{m}\cdot\text{s/rad}$ (e.g. `4.80`)
*(Feedforward is omitted as $T_{ff} \equiv 0.0$)*

If run without CLI flags, both scripts interactively prompt the operator for these variables with calibrated default fallbacks.

---

## 5. Per-Stage Zero Home Calibration (`calibrate_home`)

Whenever a payload is added or modified, mechanical shifting of the mounting clamp or changes in lever flex alter the physical bottom dead center zero reference.

Both suites now automatically recalibrate the host-side mechanical home zero at the start of **every payload stage** while the actuator is completely unenergized:

1. **De-Energized Zero Read:**
   Temporarily zeroes `Actuator.zero_offset = 0.0` and queries `motor.refresh().angle` to measure raw encoder position $\theta_{\text{raw}}$.
2. **Offset Calculation & Persistence:**
   Computes $\theta_{\text{offset}} = -\theta_{\text{raw}}$ such that $\theta_{\text{joint}} = \theta_{\text{raw}} + \theta_{\text{offset}} \equiv 0.00^\circ$.
   Persists this offset immediately into `actuator_sdk_share/applications/motor_home.json` under the active CAN ID.
3. **Interactive Guided Workflow:**
   Prompts the operator:
   ```text
   >>> Position the arm at physical bottom dead center (0.0° hang equilibrium).
   >>> Press [Enter] to calibrate new home zero and begin STAGE X/4:
   ```
   Outputs confirmation:
   `[HOME] Calibrated ID 5: motor-frame -30.64° set to 0.00° (offset +30.64°, saved to motor_home.json)`

---

## 6. Dedicated Logging Directories (`system_id_with_Tff` & `system_id_without_Tff`)

All test logs, raw streams, summary CSVs, and markdown reports are routed into dedicated directories:
* **With Feedforward Suite:** [`system_id_with_Tff/`](file:///home/pranit/Documents/actuator_sdk_can_fd/system_id_with_Tff)
* **Without Feedforward Suite:** [`system_id_without_Tff/`](file:///home/pranit/Documents/actuator_sdk_can_fd/system_id_without_Tff)

Both suites reproduce the exact logging system from `actuator_sdk_share/applications/joitctrl.py`:

1. **`_Tee` Real-Time Interception:**
   Wraps `sys.stdout` to mirror every terminal line directly to disk while prefixing elapsed runtime with millisecond precision:
   ```text
   <elapsed h:mm:ss.mmm>  <stdout line>
   ```
2. **Log File Header & Dedicated Directory:**
   Saved directly to `system_id_with_Tff/` (or `system_id_without_Tff/`):
   ```text
   # started : 2026-11-03 16:35:00 +0530
   # note    : sysid_with_tff_id5
   # command : applications/system_id_with_tff.py --id 5 --kp 120 --kd 4.8 --tff 3.0
   # columns : <elapsed h:mm:ss.mmm>  <stdout line>
   ```
3. **Raw Telemetry Stream Matching `joitctrl.py`:**
   Taps `bus.transaction` to intercept the 8-byte raw CAN response and outputs:
   ```text
   0:00:01.614  raw=05 80 b4 80 07 fe 79 00  pos=   +0.00°  vel=   +0.6°/s (  +0.1rpm)  torque= -0.03N·m  vbus=47.85V
   ```
4. **Diagnostic Lifecycle Messages:**
   - `motor: delta (torque range ±44.46 N·m)`
   - `cmd: p=+0° v=+0°/s kp=120 kd=4.8 t_ff=+3N·m @50Hz Ctrl-C to stop. [home -30.64°]`
   - `[ramp] OFF — stepping straight to the setpoint (--budget 0)`
   - `[hold] arrived at +90.00° after 1.20s — holding 3.0s`
   - `[peak] +8.45 N·m at +89.92°`

---

## 7. Internal Code Working Flow

The following Mermaid diagram details the execution lifecycle of both scripts:

```mermaid
flowchart TD
    Start(["Launch Suite (with or without Tff)"]) --> Parse["Parse Inputs (--id, --kp, --kd, optional --tff)<br/>Install _Tee logger into sys.stdout"]
    Parse --> InitLog["Create moveto-*.log in system_id_with_Tff/<br/>Write header (# started, # note, # command, # columns)"]
    InitLog --> StageLoop{"Iterate 4 Payload Stages:<br/>1. no_load<br/>2. with_lever<br/>3. payload_2.5kg<br/>4. payload_5kg"}
    
    subgraph Stage_Execution ["Payload Stage Lifecycle"]
        StageLoop --> PromptUser["Prompt User:<br/>'Place at 0.0° hang equilibrium and press [Enter]'"]
        PromptUser --> Connect["Instantiate SystemIdSuite<br/>open_transport('fdb0' @ 1Mbps)<br/>Tap bus.transaction for raw frame bytes"]
        Connect --> CalHome["calibrate_home():<br/>Read de-energized encoder angle<br/>Save new offset to motor_home.json"]
        
        CalHome --> EnableCenter["enable_and_center():<br/>Send 0xFC Enable Motor Mode<br/>Cosine S-Curve to 0.0° hang equilibrium (capped [0°, 180°])"]
        
        EnableCenter --> Test1["Step 1: test_standstill_noise()<br/>Hold 0.0° for 3.0s @ 50Hz<br/>Stream raw telemetry matching joitctrl.py<br/>Extract σ_pos and σ_τ"]
        
        Test1 --> Test2["Step 2: test_breakaway_stiction()<br/>Ramp open-loop torque at 0.20 Nm/s (0° to 10°)<br/>Extract Ts = |τ_up - τ_down| / 2"]
        
        Test2 --> Test3["Step 3: test_gravity_regression()<br/>Waypoints at 30°, 60°, 90°, 120°, 150°<br/>With Tff: apply sinusoidal feedforward<br/>Without Tff: pure PD hold (measure droop)<br/>Fit G_peak · sin(θ - θ_0)"]
        
        Test3 --> Test4["Step 4: test_inertia_acceleration()<br/>Open-loop torque pulse (2.5 Nm, 0.20s)<br/>Enforce safety cap θ ≤ 25.0°<br/>Calculate J_total = τ / α"]
        
        Test4 --> Test5["Step 5: test_dynamic_friction()<br/>Constant velocity sweeps @ 10°, 20°, 30°/s<br/>Traverse range [25°, 155°] strictly inside [0°, 180°]<br/>Fit τ = Tc · sgn(ω) + bv · ω"]
        
        Test5 --> Test6["Step 6: test_step_response()<br/>Unleashed Heaviside steps at 90.0° (--budget 0)<br/>Stroke A: 85° → 90° | Stroke B: 95° → 90°<br/>Extract settled angle, droop e_ss, %OS, N_ring, σ_τ"]
        
        Test6 --> StageDock["shutdown():<br/>Smooth S-curve transit to 0.0°<br/>motor.relax() → motor.disable()<br/>Close transport cleanly"]
    end
    
    StageDock --> StageLoop
    StageLoop -- All Stages Done --> Export["Export Consolidated Summary CSV to system_id_with_Tff/<br/>sysid_*_summary_YYYYMMDD_HHMMSS.csv"]
    Export --> Finish(["Execution Completed Successfully"])
```

---

## 8. Execution CLI Commands

### 1. Running WITH Gravity Compensation ($T_{ff}$ Active)
* **Using Command-Line Arguments:**
  ```bash
  python3 Ziegler_Nichols_Method/scripts/system_id_with_tff.py --id 5 --kp 120.0 --kd 4.80 --tff 3.00
  ```
* **Using Interactive Prompts:**
  ```bash
  python3 Ziegler_Nichols_Method/scripts/system_id_with_tff.py
  ```

### 2. Running WITHOUT Gravity Compensation (Pure PD Control)
* **Using Command-Line Arguments:**
  ```bash
  python3 Ziegler_Nichols_Method/scripts/system_id_without_tff.py --id 5 --kp 120.0 --kd 4.80
  ```
* **Using Interactive Prompts:**
  ```bash
  python3 Ziegler_Nichols_Method/scripts/system_id_without_tff.py
  ```

---

## 9. Summary Output Parameters

Both suites generate a final summary CSV containing:
* `stage_name`: `no_load`, `with_lever`, `payload_2.5kg`, `payload_5kg`
* `kp`, `kd`, `tff`: Active gains
* `sigma_pos_deg`: Position quantization dither ($^\circ$)
* `sigma_tau_nm`: Standstill torque ripple noise ($\text{N}\cdot\text{m}$)
* `stiction_ts_nm`: Static breakaway stiction ($T_s$, $\text{N}\cdot\text{m}$)
* `g_peak_nm`: Peak gravitational torque ($G_{\text{peak}}$, $\text{N}\cdot\text{m}$)
* `max_pd_droop_deg`: Maximum steady-state droop under uncompensated PD ($^\circ$) *(in without-Tff suite)*
* `j_total_kgm2`: Measured total system inertia ($J_{\text{total}}$, $\text{kg}\cdot\text{m}^2$)
* `coulomb_tc_nm`: Dynamic Coulomb friction ($T_c$, $\text{N}\cdot\text{m}$)
* `viscous_bv`: Viscous damping coefficient ($b_v$, $\text{N}\cdot\text{m}\cdot\text{s/rad}$)
* `droop_error_deg`: Step response steady-state error at $90^\circ$ ($e_{ss}$, $^\circ$)
* `overshoot_pct`: Measured transient percent overshoot ($\%OS$)
* `ringing_cycles`: Number of oscillatory zero-crossings ($N_{\text{ring}}$)
* `status`: `PASSED` or `ABORTED`
