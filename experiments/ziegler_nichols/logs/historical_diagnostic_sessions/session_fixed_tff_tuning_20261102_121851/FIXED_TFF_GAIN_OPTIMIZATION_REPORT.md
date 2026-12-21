# Fixed-Tff Multi-Angle Gain & Velocity Optimization Report
### Parameter Optimization for 2.5 kg Payload Rig with Analytical Gravity Feedforward
- **Session Timestamp:** `20261102_121851`
- **Evaluated Target Angles:** `[15.0, 30.0, 45.0, 60.0, 75.0, 90.0]`
- **Strategy:** $\tau_{ff}$ is strictly **FIXED** per angle; $(K_p, K_d, \text{speed})$ are actively optimized.
- **Optimization Objectives:** $\%OS \le 2.0\%$, $|e_{ss}| \le 0.40^\circ$, $N_{ring} \le 1$, $\sigma_\tau \le 0.25\text{ N}\cdot\text{m}$
- **Starting Position for Every Test:** Continuous $0.0^\circ$ mechanical equilibrium

---

## 1. Multi-Angle Optimized Gain Matrix

| Target Angle | Fixed $\tau_{ff}$ | Optimized $K_p^*$ | Optimized $K_d^*$ | Optimized Speed | Steady Droop | Settled %OS | Standstill Noise $\sigma_\tau$ | Iterations | Status |
|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| **15.0°** | **+1.60 N·m** |  20.4 | 3.50 | 15.0°/s | -0.36° |  3.6% | 0.052 N·m | 6 | **LOCKED** |
| **30.0°** | **+3.66 N·m** |  15.0 | 3.50 | 15.0°/s | -1.56° |  5.2% | 0.072 N·m | 6 | **LOCKED** |
| **45.0°** | **+5.50 N·m** |  15.0 | 3.50 | 15.0°/s | -2.09° |  4.6% | 0.055 N·m | 6 | **LOCKED** |
| **60.0°** | **+6.99 N·m** |  15.0 | 3.50 | 15.0°/s | -3.12° |  5.1% | 0.056 N·m | 6 | **LOCKED** |
| **75.0°** | **+8.04 N·m** |  15.0 | 3.50 | 15.0°/s | -3.48° |  4.6% | 0.058 N·m | 6 | **LOCKED** |
