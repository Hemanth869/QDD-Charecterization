# Ziegler-Nichols Multi-Angle Optimization Report (Without Tff)
- **Session Timestamp:** `20261103_192639`
- **Actuator Model:** Steadywin GIM8115-9 (`delta`, Node ID: 5)
- **Evaluation Constraint:** **`--budget 0` (Strictly Un-Leashed Steps)**
- **Feedforward Mode:** **Zero Feedforward ($T_{ff} \equiv 0.00\text{ N}\cdot\text{m}$, Pure PD Control)**
- **Steady-State Error Ceiling:** $\le 1.50^\circ$
- **Total Angles Evaluated:** 12 / 12

---

## Master Multi-Angle Gain Matrix (Without Tff)

| Angle ($\theta$) | Optimal $K_p^*$ ($\text{N}\cdot\text{m/rad}$) | Optimal $K_d^*$ ($\text{N}\cdot\text{m}\cdot\text{s/rad}$) | Feedforward $\tau_{ff}$ | Settled Angle | Final Droop ($e_{ss}$) | Ringing | Torque Noise ($\sigma_\tau$) | Status |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **15.0°** | **80.0** | **4.80** | +0.00 N·m | 13.95° | **+1.05°** | **0** | 0.058 N·m | **CONVERGED** |
| **30.0°** | **110.0** | **4.80** | +0.00 N·m | 28.74° | **+1.26°** | **0** | 0.065 N·m | **CONVERGED** |
| **45.0°** | **140.0** | **4.80** | +0.00 N·m | 43.51° | **+1.49°** | **0** | 0.059 N·m | **CONVERGED** |
| **60.0°** | **170.0** | **4.80** | +0.00 N·m | 58.54° | **+1.46°** | **0** | 0.059 N·m | **CONVERGED** |
| **75.0°** | **170.0** | **4.80** | +0.00 N·m | 73.40° | **+1.60°** | **0** | 0.048 N·m | **ITERATING** |
| **90.0°** | **170.0** | **4.80** | +0.00 N·m | 88.26° | **+1.74°** | **0** | 0.069 N·m | **ITERATING** |
| **105.0°** | **170.0** | **4.80** | +0.00 N·m | 103.29° | **+1.71°** | **0** | 0.071 N·m | **ITERATING** |
| **120.0°** | **170.0** | **4.80** | +0.00 N·m | 118.48° | **+1.52°** | **0** | 0.067 N·m | **ITERATING** |
| **135.0°** | **155.0** | **4.80** | +0.00 N·m | 133.51° | **+1.49°** | **0** | 0.064 N·m | **CONVERGED** |
| **150.0°** | **110.0** | **4.80** | +0.00 N·m | 148.54° | **+1.46°** | **0** | 0.064 N·m | **CONVERGED** |
| **165.0°** | **65.0** | **4.30** | +0.00 N·m | 163.74° | **+1.26°** | **0** | 0.060 N·m | **CONVERGED** |
| **180.0°** | **35.0** | **2.90** | +0.00 N·m | 179.77° | **+0.23°** | **0** | 0.059 N·m | **CONVERGED** |