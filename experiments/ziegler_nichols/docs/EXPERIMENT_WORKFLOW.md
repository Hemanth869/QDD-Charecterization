# Hardware-in-the-Loop (HIL) Experimental Workflow & Safety Protocols

This document details the hardware configuration, safety tripwires, communication architecture, and step-by-step experimental workflow utilized to test and validate controller gains across all 19 operating angles.

---

## 1. Experimental Setup & Bench Architecture

### 1.1 Physical Hardware Components
1. **Actuator:** Steadywin GIM8115-9 BLDC Motor with an integrated 9:1 single-stage planetary gearbox.
   - **Internal Controller:** SDC303 (Addverb firmware).
   - **Protocol:** MIT Impedance Mode (5-parameter packet: $p, v, K_p, K_d, \tau_{ff}$).
   - **Bus Voltage:** $48.2\text{ V}$ nominal DC supply.
2. **Payload Arm:**
   - **Arm Length:** $0.485\text{ m}$ aluminum structural bar ($m_{link} = 0.350\text{ kg}$).
   - **End-Effector Mass:** $2.500\text{ kg}$ bolted steel test mass.
   - **Total System Inertia:** $J_{total} = 0.6808\text{ kg}\cdot\text{m}^2$.
3. **Communication Bus:**
   - **Adapter:** Waveshare USB-CAN-FD-B (user-space ZCAN driver via `libusb`).
   - **Interface Identifier:** `fdb0`.
   - **Bitrate:** $1,000,000\text{ bps}$ ($1\text{ Mbps}$).
   - **Node ID:** `5`.

### 1.2 Coordinate System & Calibrated Datum
- **$0.0^\circ$ Datum:** Vertical bottom-dead-center (hang equilibrium).
- **$+90.0^\circ$ Datum:** Horizontal arm position pointing forward (maximum static gravity torque: $+3.00\text{ N}\cdot\text{m}$).
- **$+180.0^\circ$ Datum:** Vertical top-dead-center (inverted pendulum equilibrium).
- **$+270.0^\circ$ Datum:** Horizontal arm position pointing backward (maximum reverse gravity torque: $-3.00\text{ N}\cdot\text{m}$).
- **Encoder Home Offset:** Persistent host-side zero offset stored in [`motor_home.json`](file:///home/pranit/Documents/actuator_sdk_can_fd/actuator_sdk_share/applications/motor_home.json):
  $$\theta_{zero} = -30.64^\circ$$

---

## 2. Mandatory Safety Interlocks & Mitigations

During initial testing on the 2.5 kg rig, three critical hardware hazards were discovered and permanently resolved in software:

### 2.1 Hazard 1: The QDD Gravity Plummet Bug
- **Phenomenon:** When individual CLI processes exit, the SDK sends `motor.relax()` and `motor.disable()`. Because the planetary gearbox is low-reduction (9:1) and backdrivable, cut motor power allows the 2.5 kg steel mass to freefall under gravity, violently bottoming out. When a subsequent CLI process initiates from an uncalibrated fallen position, it pulls abruptly with full torque.
- **Permanent Solution:** All multi-step evaluations, holding phases, and return paths are executed within a **single continuously energized Python session**. The arm is returned to $0.0^\circ$ hanging equilibrium via a controlled S-curve before power is disconnected.

### 2.2 Hazard 2: The Unclamped Firmware Current Bug
- **Phenomenon:** In the motor controller firmware (`foc.c:514`), `i_q_des` is unclamped. A pure large-angle Heaviside step from $0^\circ \to 90^\circ$ demands over $140\text{ N}\cdot\text{m}$ ($95\text{ A}$ current), blowing inverter limits and causing runaway spinning.
- **Permanent Solution:**
  1. All large transitions use a **cosine S-curve trajectory generator** (`smooth_ramp`).
  2. For step evaluations, the setpoint is moved in small $\pm 5.0^\circ$ increments around the target operating angle under `--budget 0` to evaluate pure un-leashed bandwidth safely without saturating current loops.

### 2.3 Hazard 3: Actuator Overheating
- **Phenomenon:** Continuously holding a 2.5 kg payload horizontally at $90^\circ$ draws sustained stator current ($I_{phase} \approx 6.5\text{ A}$), increasing stator temperatures rapidly.
- **Permanent Solution (Batch Execution Rule):**
  - Run at most **2 test angles** in any single run.
  - Return the arm to $0.0^\circ$ hang equilibrium between iterations to remove gravity load.
  - Settle compliant at $0.0^\circ$ for $2.0\text{ seconds}$ before shutting down.

---

## 3. End-to-End Sequence Diagram

The interaction sequence between the host optimization engine, the CAN-FD transport, the motor firmware, and the physical test rig is shown below:

```mermaid
sequenceDiagram
    autonumber
    participant Host as Antigravity Optimizer (Host PC)
    participant CAN as Waveshare USB-CAN-FD-B (fdb0)
    participant Motor as Steadywin GIM8115-9 Controller
    participant Arm as 2.5 kg Payload Rig

    Note over Host,Arm: Phase 1: Preflight & Safety Initialization
    Host->>CAN: Open transport (bitrate = 1,000,000 bps)
    CAN-->>Host: Transport handle OK
    Host->>Motor: Send 0xFC (Enable Motor Mode)
    Motor-->>Host: Status reply (Mode = 1, Angle = θ_init)
    alt |θ_init| > 1.0°
        Host->>Motor: Smooth Cosine S-Curve to 0.0° (20°/s)
        Motor->>Arm: Apply gentle alignment torque
        Arm-->>Motor: Settled at 0.0° hang equilibrium
    end

    Note over Host,Arm: Phase 2: Dual-Stroke Evaluation (Iteration k)
    Host->>Motor: Transit smoothly to (θ_target - 5.0°)
    Host->>Motor: Heaviside Step Demand to θ_target (Kp, Kd, τ_ff)
    loop 3.5s @ 50 Hz (Stroke A)
        Motor->>Arm: Command τ = Kp*(θ_des - θ) - Kd*v + τ_ff
        Arm-->>Motor: Encoder position & current feedback
        Motor-->>Host: Packet (pos, vel, torque, vbus)
    end

    Host->>Motor: Transit smoothly to (θ_target + 5.0°)
    Host->>Motor: Heaviside Step Demand to θ_target (Kp, Kd, τ_ff)
    loop 3.5s @ 50 Hz (Stroke B)
        Motor->>Arm: Command τ = Kp*(θ_des - θ) - Kd*v + τ_ff
        Arm-->>Motor: Encoder position & current feedback
        Motor-->>Host: Packet (pos, vel, torque, vbus)
    end

    Note over Host,Arm: Phase 3: Cooling Transit & Feature Extraction
    Host->>Motor: Cosine S-Curve ramp back to 0.0° (20°/s)
    Host->>Motor: Hold at 0.0° with soft compliance (Kp=20, Kd=1.5) for 2.0s
    Host->>Host: Extract e_ss, %OS, N_ring, σ_τ, Δθ_deadband
    Host->>Host: Evaluate Convergence Criteria

    alt Criteria Met
        Host->>Host: Lock Gains (Kp*, Kd*, τ_ff) & Generate Markdown/CSV
    else Criteria Not Met
        Host->>Host: Update (Kp += 15.0 or Kd += 0.40) & Repeat Phase 2
    end

    Note over Host,Arm: Phase 4: Safe De-energization
    Host->>Motor: motor.relax() (Zero all command fields)
    Host->>Motor: motor.disable() (0xFD Mode Exit)
    Host->>CAN: transport.close()
    Note over Host,Arm: Actuator safely parked and unpowered
```

---

## 4. Test Step Execution Protocol

For each of the 19 target angles:
1. **Target Angle Loading:** Read the target setpoint $\theta_{target} \in [0^\circ, 330^\circ]$.
2. **Fixed Feedforward Initialization:**
   $$\tau_{ff} = \begin{cases} +3.00\text{ N}\cdot\text{m} & \text{if } 0^\circ \le \theta_{target} \le 180^\circ \\ -3.00\text{ N}\cdot\text{m} & \text{if } 180^\circ < \theta_{target} \le 360^\circ \end{cases}$$
3. **Stroke A (Upward Step):**
   - Approach waypoint: $\theta_{target} - 5.0^\circ$.
   - Unleashed Heaviside step: Instantaneous setpoint shift to $\theta_{target}$.
   - Hold duration: $3.5\text{ seconds}$ at $50\text{ Hz}$ ($175$ telemetry frames).
4. **Stroke B (Downward Step):**
   - Approach waypoint: $\theta_{target} + 5.0^\circ$.
   - Unleashed Heaviside step: Instantaneous setpoint shift to $\theta_{target}$.
   - Hold duration: $3.5\text{ seconds}$ at $50\text{ Hz}$ ($175$ telemetry frames).
5. **Cooling Descent:**
   - Smooth ramp down to $0.0^\circ$ at $20.0^\circ/\text{s}$.
   - Rest compliant at $0.0^\circ$ for $2.0\text{ seconds}$.
6. **Feature Computation (Last 40% of Hold Window):**
   - Settled angle: $\bar{\theta} = \frac{1}{M} \sum_{i=N-M}^{N} \theta_i$.
   - Steady-state droop: $e_{ss} = \theta_{target} - \bar{\theta}$.
   - Peak overshoot: $\%OS = \frac{|\theta_{peak} - \bar{\theta}|}{|\bar{\theta} - \theta_{start}|} \times 100\%$.
   - Torque ripple noise: $\sigma_\tau = \sqrt{\frac{1}{M} \sum (\tau_i - \bar{\tau})^2}$.
   - Ringing cycles: Zero-crossings beyond $\pm 0.20^\circ$ deadband divided by 2.
   - Coulomb friction hysteresis: $\Delta \theta = |\bar{\theta}_B - \bar{\theta}_A|$.
7. **Convergence Decision:**
   - Require: $|e_{ss}| \le 1.50^\circ$, $\%OS \le 2.0\%$ (or $K_d \ge 4.80$), $N_{ring} \le 1$, $\sigma_\tau \le 0.250\text{ N}\cdot\text{m}$, and boundary overshoot observed at least once.
8. **Logging & Archival:**
   - Commit iteration logs to `history_angle_XXXdeg.csv`.
   - Compile individual report `REPORT_ANGLE_XXXdeg.md`.
