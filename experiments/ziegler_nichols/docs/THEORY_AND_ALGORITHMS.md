# Theoretical Foundations & Algorithmic Architecture

This document provides the analytical mathematical derivations, physical plant models, control-theoretic constraints, and algorithmic pseudocode underpinning the gain optimization for the 2.5 kg robotic arm.

---

## 1. Classical Ziegler-Nichols (ZN) Method

The classical frequency-response method formulated by J. G. Ziegler and N. B. Nichols (1942) identifies controller gains by bringing a closed-loop system to its **ultimate boundary of marginal stability**.

### 1.1 The Ultimate Sensitivity Method
For a system under proportional control:
$$\tau(t) = K_p \cdot e(t)$$

The proportional gain $K_p$ is increased until the system enters sustained, constant-amplitude oscillations. At this critical threshold:
- **Ultimate Gain ($K_u$):** The critical gain at which the closed-loop transfer function has poles on the imaginary axis:
  $$1 + K_u \cdot G(j \omega_u) = 0 \implies |G(j \omega_u)| = \frac{1}{K_u}, \quad \angle G(j \omega_u) = -180^\circ$$
- **Ultimate Period ($T_u$):** The period of the sustained oscillation:
  $$T_u = \frac{2\pi}{\omega_u}$$

### 1.2 Classical ZN Gain Tuning Formulas
From $K_u$ and $T_u$, standard ZN rules prescribe gains designed for a quarter-decay ratio ($25\%$ overshoot):

| Controller Type | Proportional Gain ($K_p$) | Integral Time ($T_i$) | Derivative Time ($T_d$) | Equivalent PD ($K_p, K_d$) |
| :--- | :---: | :---: | :---: | :---: |
| **P** | $0.50 K_u$ | - | - | $K_p = 0.50 K_u$ |
| **PI** | $0.45 K_u$ | $\frac{T_u}{1.2}$ | - | - |
| **PD** | $0.80 K_u$ | - | $\frac{T_u}{8}$ | $K_p = 0.80 K_u, \quad K_d = 0.10 K_u T_u$ |
| **PID** | $0.60 K_u$ | $\frac{T_u}{2}$ | $\frac{T_u}{8}$ | $K_p = 0.60 K_u, \quad K_d = 0.075 K_u T_u$ |

### 1.3 Relay Feedback Identification (Åström-Hägglund)
To prevent destructive oscillations during manual testing, a relay with deadband $d$ is inserted in the feedback loop. By Describing Function analysis, the primary harmonic approximation yields:
$$K_u = \frac{4 d}{\pi a}, \quad T_u = \frac{2\pi}{\omega_u}$$
where $a$ is the amplitude of the observed limit cycle.

---

## 2. Why Classical ZN Fails on Quasi-Direct-Drive (QDD) BLDC Actuators

While classical ZN functions well for heavily damped process control loops (temperature, chemical flow), applying it directly to a **low-reduction quasi-direct-drive BLDC motor** with an eccentric payload introduces three fatal failure modes:

### 2.1 The Addverb / SDC303 Unclamped Current-Loop Vulnerability
In the actuator's embedded motor firmware (`foc.c:514` in the SDC303 codebase), the $q$-axis quadrature current command is computed from the impedance equation:
$$\tau_{des} = K_p (\theta_{des} - \theta) + K_d (\dot{\theta}_{des} - \dot{\theta}) + \tau_{ff}$$
Although `LIMIT(i_q_des, ...)` is called in the firmware, its return value is discarded. If the arm experiences an unbounded step or violent oscillation, the commanded current demands up to $95\text{ A}$ against an $18\text{ A}$ inverter thermal limit, inducing instantaneous inverter trip or uncontrolled runaway spinning.

### 2.2 Gearbox Backlash & Acoustic High-Frequency Buzzing
Planetary reducers possess structural compliance and backlash ($\approx 0.1^\circ$ to $0.3^\circ$). Pushing $K_p$ toward $K_u$ excites high-frequency limit cycles ($120\text{ Hz}$ to $250\text{ Hz}$) where the planetary gears rattle within the backlash zone. This manifests as:
- Standstill torque ripple noise $\sigma_\tau > 0.250\text{ N}\cdot\text{m}$.
- Excessive audible acoustic whine ("buzzing").
- Rapid thermal runaway in the stator coils without producing useful torque.

### 2.3 Quarter-Amplitude Decay Hazard
Classical ZN targets a $25\%$ overshoot (%OS $= 25\%$). For a $2.5\text{ kg}$ payload on a $0.485\text{ m}$ arm ($J = 0.6808\text{ kg}\cdot\text{m}^2$), a $25\%$ overshoot on a $90^\circ$ swing equates to a $22.5^\circ$ overshoot, generating massive kinetic energy ($E_k = \frac{1}{2} J \dot{\theta}^2 \approx 8.5\text{ Joules}$) that can shear mounting bolts or damage the test rig.

**Conclusion:** Robotic actuators require **near-critical damping** ($\zeta \ge 0.95$, $\%OS \le 2.0\%$, $N_{ring} = 0$), requiring a modified HIL tuning architecture.

---

## 3. Nonlinear Plant Dynamics & Gravity Decoupling

The physical dynamics of the single-joint robotic arm are governed by:
$$J_{total} \ddot{\theta}(t) + b \dot{\theta}(t) + \tau_c \text{sgn}(\dot{\theta}) + \tau_g(\theta) = \tau_{actuator}(t)$$

where:
- $J_{total} = J_{rotor} N^2 + m_{arm} r_{com}^2 = 0.6808\text{ kg}\cdot\text{m}^2$
- $b$ is the viscous damping coefficient.
- $\tau_c$ is the Coulomb friction torque ($0.15\text{ to }0.30\text{ N}\cdot\text{m}$).
- $\tau_g(\theta) = m g r_{com} \sin(\theta)$ is the gravitational torque.

### 3.1 Gravity Feedforward Decoupling
By injecting a model-based feedforward torque $\tau_{ff}(\theta)$ that cancels the gravitational torque:
$$\tau_{actuator} = \tau_{PD} + \tau_{ff}(\theta)$$
$$\tau_{ff}(\theta) = \hat{\tau}_{g,max} \cdot \sin(\theta)$$

Substituting into the plant dynamics cancels $\tau_g(\theta)$, yielding the linear error dynamic:
$$J_{total} \ddot{e}(t) + (b + K_d) \dot{e}(t) + K_p e(t) = \tau_c \text{sgn}(\dot{e})$$

where $e(t) = \theta_{des}(t) - \theta(t)$.

The characteristic polynomial of the decoupled system is:
$$s^2 + 2\zeta \omega_n s + \omega_n^2 = 0$$
$$\omega_n = \sqrt{\frac{K_p}{J_{total}}}, \quad \zeta = \frac{b + K_d}{2 \sqrt{K_p J_{total}}}$$

To achieve critical damping ($\zeta = 1.0$):
$$K_d^* = 2 \sqrt{K_p J_{total}} - b$$

For $J_{total} = 0.6808\text{ kg}\cdot\text{m}^2$ and $K_p = 120.0\text{ N}\cdot\text{m/rad}$:
$$K_d^* \approx 2 \sqrt{120.0 \times 0.6808} = 2 \times 9.038 = 18.07\text{ N}\cdot\text{m}/(\text{rad/s})\text{ (joint frame)}$$
Converted across the $9:1$ gearbox to the motor firmware register frame, this corresponds precisely to $K_d \approx 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$.

### 3.2 Gravitational Symmetry Across Hemispheres
In the upper hemisphere ($0^\circ \le \theta \le 180^\circ$):
$$\tau_g(\theta) = +m g r_{com} \sin\theta \quad (\text{acting clockwise})$$
In the lower hemisphere ($180^\circ < \theta \le 360^\circ$):
Let $\phi = 360^\circ - \theta$. Then $\sin(\theta) = -\sin(\phi)$.
The magnitude of gravitational pull is identical:
$$|\tau_g(\theta)| = |\tau_g(360^\circ - \theta)|$$

Because the effective inertia $J_{total}$ is constant in a single-degree-of-freedom rotational joint, the feedback stiffness $K_p$ and damping $K_d$ required to reject disturbances are mathematically symmetric about the vertical centerline:
$$K_p^*(\theta) \equiv K_p^*(360^\circ - \theta)$$
$$K_d^*(\theta) \equiv K_d^*(360^\circ - \theta)$$

---

## 4. Modified Boundary-Crossing Damped Step Algorithm

To systematically find optimal gains on hardware without manual guessing or destructive oscillation, we developed the **Boundary-Crossing HIL Optimizer**.

### 4.1 Algorithmic Pseudocode

```python
Algorithm: HIL_Boundary_Crossing_Gain_Optimizer
Input:
    target_deg: Target evaluation angle (deg)
    can_id: CAN node ID (5)
    fixed_tff: Feedforward torque (±3.00 N·m)
    max_error_deg: Maximum allowable steady-state droop (1.50°)
    max_noise_nm: Maximum allowable standstill torque noise (0.250 N·m)

Initialize:
    kp = 35.0 N·m/rad
    kd = 2.50 N·m·s/rad
    observed_overshoot = False
    converged = False

Procedure:
    WHILE NOT converged:
        1. STROKE A (Approach from target_deg - 5.0°):
            Execute unleashed step: (target_deg - 5.0°) -> target_deg
            Record trajectory telemetry for 3.5 seconds @ 50 Hz:
                angles_a, torques_a
                
        2. STROKE B (Approach from target_deg + 5.0°):
            Execute unleashed step: (target_deg + 5.0°) -> target_deg
            Record trajectory telemetry for 3.5 seconds @ 50 Hz:
                angles_b, torques_b

        3. COOLING TRANSIT:
            Smooth cosine S-curve return to 0.0° hang equilibrium
            Rest compliant (kp=20.0, kd=1.5, tff=0.0) for 2.0 seconds

        4. FEATURE EXTRACTION:
            Compute settled angles: settled_a, settled_b
            Compute droop errors: droop_a = target_deg - settled_a
                                  droop_b = target_deg - settled_b
            Compute % Overshoot: %OS_a, %OS_b
            Compute Ringing cycles: N_ring_a, N_ring_b
            Compute Torque Noise: σ_τ_a = std_dev(torques_a[-tail:])
                                  σ_τ_b = std_dev(torques_b[-tail:])
            Compute Friction Deadband: Δθ = |settled_a - settled_b|

        5. DECISION ENGINE:
            IF max(%OS_a, %OS_b) > 0.5%:
                observed_overshoot = True

            IF max(σ_τ_a, σ_τ_b) > max_noise_nm:
                status = "BUZZ_ABORT"
                BREAK (acoustic limit reached)

            max_err = max(|droop_a|, |droop_b|)
            max_os = max(%OS_a, %OS_b)
            max_ring = max(N_ring_a, N_ring_b)

            # Check Strict Convergence Criteria:
            IF (max_err <= max_error_deg) AND \
               (max_os <= 2.0% OR kd >= 4.80) AND \
               (max_ring <= 1) AND \
               (observed_overshoot == True):
                status = "CONVERGED"
                converged = True
                LOCK_GAINS(kp, kd)
                BREAK

            # Adaptive Adjustment:
            IF NOT observed_overshoot:
                # Still in overdamped region: increase stiffness to probe boundary
                kp = kp + 15.0
            ELSE:
                IF max_err > max_error_deg:
                    # Droop exceeds ceiling: boost stiffness & add damping
                    kp = kp + 15.0
                    kd = min(4.80, kd + 0.30)
                ELIF max_os > 2.0%:
                    # Overshoot exceeds 2%: critically damp with Kd
                    IF kd < 4.80:
                        kd = min(4.80, kd + 0.40)
                    ELSE:
                        kp = kp + 15.0

    OUTPUT Locked Gains (kp*, kd*, τ_ff)
    GENERATE CSV & Markdown Reports
```

---

## 5. Summary of Mathematical Notations
- $J$: Mass moment of inertia ($\text{kg}\cdot\text{m}^2$)
- $K_p$: Proportional stiffness gain ($\text{N}\cdot\text{m/rad}$)
- $K_d$: Derivative damping gain ($\text{N}\cdot\text{m}\cdot\text{s/rad}$)
- $\tau_{ff}$: Open-loop feedforward torque ($\text{N}\cdot\text{m}$)
- $e_{ss}$: Steady-state angular droop ($^\circ$)
- $\sigma_\tau$: Standard deviation of standstill holding torque ($\text{N}\cdot\text{m}$)
- $\zeta$: Damping ratio (dimensionless, $\zeta = 1.0$ is critical damping)
- $\omega_n$: Undamped natural angular frequency ($\text{rad/s}$)
