# Execution Guide

Quick-start commands for running Digital Twin simulations, benchmarks, and hardware control suites from the repository root.

---

## 1. Prerequisites

- **OS:** Linux (Ubuntu 20.04 / 22.04+ recommended)
- **Python:** 3.8+ with `numpy`, `scipy`, `matplotlib`
- **Hardware Interface (for live rig):** Waveshare USB-CAN-FD-B (`fdb0` at `1 Mbps`), `24 V_DC` power supply, Steadywin GIM8115-9 (`CAN ID 5`)

---

## 2. Digital Twin & Simulation Benchmarks

Run the offline Digital Twin simulations and multi-payload benchmarks from `controllers/sp_adrc/`:

```bash
cd controllers/sp_adrc

# Run the actuator simulation (Model 2)
python3 model2_actuator_simulation.py

# Run the advanced robust digital twin
python3 advanced_robust_digital_twin.py

# Benchmark CTC vs. SP-ADRC on the Digital Twin
python3 benchmark_ctc_vs_sp_adrc_digital_twin.py

# Benchmark SP-ADRC across all payload regimes (0.00, 2.75, 5.25 kg)
python3 benchmark_sp_adrc_all_payloads.py
```

---

## 3. Hardware Control Suite

> **Safety Note:** Ensure the pendulum arm has clear swing radius, the emergency DC breaker is accessible, and `motor_home.json` is calibrated before energizing the actuator.

```bash
cd controllers/sp_adrc

# Run the SP-ADRC hardware test suite
python3 run_sp_adrc_hardware_suite.py
```

---

## 4. Ziegler-Nichols & Angle Characterization

- **Ziegler-Nichols scripts & logs:** `experiments/ziegler_nichols/scripts/`
- **Angle-by-angle characterization ($0^\circ\text{–}330^\circ$):** `experiments/angle_characterization/`
- **CTC validation logs & summary reports:** `logs/ctc_validation/`
- **Comparison plots & metrics:** `results/comparison_graphs/`
