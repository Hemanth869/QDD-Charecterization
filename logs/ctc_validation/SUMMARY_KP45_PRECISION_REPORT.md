# High-Stiffness CTC Validation Summary (Kp = 45.0, Kd = 2.50)
- **Execution Timestamp:** `2026-11-02 15:54:33`
- **Actuator:** Node ID 5 on `fdb0`
- **Payload:** 2.75 kg Bolted Arm
- **Gains:** $K_p = 45.0\text{ N}\cdot\text{m/rad}$, $K_d = 2.50\text{ N}\cdot\text{m}\cdot\text{s/rad}$, Budget = $13.1\text{ N}\cdot\text{m}$
- **Inter-Command Break:** 7 seconds stationary after confirming 0° rest

## Performance Table across 7 Precision Runs

| # | Target (°) | $t_{ff}$ (N·m) | Target Req | Settled (°) | Error (°) | Hold $\tau$ (N·m) | Peak $\tau$ (N·m) | Log File |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| 01 | **30.0°** | **+3.64** | `< 0.25°` | **30.73°** | **+0.73°** | +3.34 | +3.59 | `moveto-20261102-155228-id5-kp45_p30.log` |
| 02 | **45.0°** | **+5.47** | `< 0.25°` | **46.09°** | **+1.09°** | +5.15 | +5.61 | `moveto-20261102-155244-id5-kp45_p45.log` |
| 03 | **60.0°** | **+6.95** | `< 0.25°` | **61.45°** | **+1.45°** | +6.61 | +7.24 | `moveto-20261102-155301-id5-kp45_p60.log` |
| 04 | **90.0°** | **+8.52** | `< 0.25°` | **91.68°** | **+1.68°** | +8.20 | +8.87 | `moveto-20261102-155318-id5-kp45_p90.log` |
| 05 | **120.0°** | **+7.92** | `< 0.35°` | **121.73°** | **+1.73°** | +7.29 | +9.17 | `moveto-20261102-155338-id5-kp45_p120.log` |
| 06 | **150.0°** | **+5.30** | `< 0.35°` | **151.29°** | **+1.29°** | +4.77 | +9.09 | `moveto-20261102-155358-id5-kp45_p150.log` |
| 07 | **170.0°** | **+2.78** | `< 0.35°` | **170.66°** | **+0.66°** | +2.34 | +9.07 | `moveto-20261102-155418-id5-kp45_p170.log` |