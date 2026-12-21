# Angle Optimization Report: 60.0° (Fixed Tff = +3.00 N·m)
- **Session Timestamp:** `20261102_142802`
- **CAN Node ID:** 5 (`delta`, `fdb0`)
- **Operating Target:** 60.0°
- **Fixed Feedforward:** $\tau_{ff} = +3.00\text{ N}\cdot\text{m}$ (**Strict Rule**)
- **Steady-State Error Requirement:** $\le 1.50^\circ$
- **Convergence Status:** **CONVERGED**

---

## Iterative Convergence Progress

| Iter | $K_p$ | $K_d$ | $T_{ff}$ | Settled A | Droop A | %OS A | Ringing | Noise $\sigma_\tau$ | Peak $\tau$ | Deadband | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| 01 | 35.0 | 2.50 | 3.0 | 57.44° | +2.56° | 3.4% | 0 | 0.052 N·m | 10.46 N·m | 0.33° | **ITERATING** |
| 02 | 50.0 | 2.80 | 3.0 | 58.28° | +1.72° | 10.0% | 0 | 0.065 N·m | 12.02 N·m | 0.33° | **ITERATING** |
| 03 | 65.0 | 3.10 | 3.0 | 58.45° | +1.55° | 17.2% | 0 | 0.058 N·m | 13.32 N·m | 0.00° | **ITERATING** |
| 04 | 80.0 | 3.40 | 3.0 | 58.61° | +1.39° | 20.0% | 0 | 0.058 N·m | 14.65 N·m | 0.17° | **ITERATING** |
| 05 | 80.0 | 3.80 | 3.0 | 58.78° | +1.22° | 12.9% | 0 | 0.057 N·m | 14.23 N·m | 0.17° | **ITERATING** |
| 06 | 80.0 | 4.20 | 3.0 | 58.78° | +1.22° | 9.7% | 0 | 0.061 N·m | 14.08 N·m | 0.17° | **ITERATING** |
| 07 | 80.0 | 4.60 | 3.0 | 58.78° | +1.22° | 6.5% | 0 | 0.065 N·m | 13.67 N·m | 0.17° | **ITERATING** |
| 08 | 80.0 | 4.80 | 3.0 | 58.78° | +1.22° | 3.2% | 0 | 0.072 N·m | 13.60 N·m | 0.17° | **CONVERGED** |

---

## Locked Gains for this Angle

- **$K_p^* = 80.0\text{ N}\cdot\text{m/rad}$**
- **$K_d^* = 4.80\text{ N}\cdot\text{m}\cdot\text{s/rad}$**
- **$T_{ff}^* = +3.00\text{ N}\cdot\text{m}$**
- **Settled Holding Angle:** $58.78^\circ$
- **Final Error:** $+1.22^\circ$ (Requirement: $\le 1.5^\circ$)
- **Standstill Noise:** $0.072\text{ N}\cdot\text{m}$
- **Friction Deadband:** $0.17^\circ$