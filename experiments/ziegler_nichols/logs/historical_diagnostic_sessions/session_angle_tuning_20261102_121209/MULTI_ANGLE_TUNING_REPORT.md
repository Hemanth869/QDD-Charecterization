# Multi-Angle Controller Gain & Feedforward Identification Report
### Quantitative Parameter Lock for Steadywin GIM8115-9 (2.5 kg Bolted Rig)
- **Session Timestamp:** `20261102_121209`
- **Evaluated Target Angles:** `[15.0, 30.0, 45.0, 60.0, 75.0, 90.0]`
- **Optimization Objectives:** $\%OS \le 2.0\%$, $|e_{ss}| \le 0.30^\circ$, $N_{ring} \le 1$, $\sigma_\tau \le 0.25\text{ N}\cdot\text{m}$
- **Starting Position for Every Test:** Continuous $0.0^\circ$ mechanical hanging zero

---

## 1. Angle-by-Angle Converged Gains Matrix

| Target Angle | Locked $K_p^*$ | Locked $K_d^*$ | Locked $\tau_{ff}^*$ | Measured Droop | Settled %OS | Standstill Noise $\sigma_\tau$ | Iterations | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| **15.0°** |  15.0 | 3.20 | **+1.31 N·m** | -0.20° |  3.6% | 0.054 N·m | 4 | **LOCKED** |
| **30.0°** |  15.0 | 3.20 | **+2.88 N·m** | -0.22° |  0.7% | 0.065 N·m | 4 | **CONVERGED** |
| **45.0°** |  15.0 | 3.20 | **+4.43 N·m** | -0.09° |  0.2% | 0.055 N·m | 4 | **CONVERGED** |
| **60.0°** |  15.0 | 3.20 | **+5.72 N·m** | -0.14° |  0.5% | 0.060 N·m | 4 | **CONVERGED** |
| **75.0°** |  15.0 | 3.20 | **+6.48 N·m** | +0.19° |  0.0% | 0.065 N·m | 4 | **CONVERGED** |
| **90.0°** |  15.0 | 3.20 | **+6.98 N·m** | -0.01° |  0.0% | 0.058 N·m | 3 | **CONVERGED** |
