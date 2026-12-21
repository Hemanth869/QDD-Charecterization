# Angle Optimization Report: 45.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_142608`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 45.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 43.75° | +1.25° | 6.9% | 0 | 0.062 N·m | 9.11 N·m | 0.17° | **ITERATING** |
| 02 | 35.0 | 2.90 | 3.0 | 43.75° | +1.25° | 3.3% | 0 | 0.060 N·m | 8.96 N·m | 0.17° | **ITERATING** |
| 03 | 35.0 | 3.30 | 3.0 | 43.58° | +1.42° | 0.0% | 0 | 0.065 N·m | 8.70 N·m | 0.17° | **ITERATING** |
| 04 | 35.0 | 3.70 | 3.0 | 43.42° | +1.58° | 0.0% | 0 | 0.055 N·m | 8.46 N·m | 0.33° | **ITERATING** |
| 05 | 50.0 | 4.00 | 3.0 | 43.92° | +1.08° | 3.4% | 0 | 0.066 N·m | 9.50 N·m | 0.00° | **ITERATING** |
| 06 | 50.0 | 4.40 | 3.0 | 43.92° | +1.08° | 0.0% | 0 | 0.060 N·m | 9.20 N·m | 0.00° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 50.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.40\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $43.92^\circ$
- **Final Error:** $+1.08^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.060\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.00^\circ$