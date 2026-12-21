# QDD Actuator Characterization & Control

System identification, digital twin modeling, and control optimization (CTC, Ziegler-Nichols PID, and SP-ADRC) for a Quasi-Direct Drive (QDD) actuator.

## Repository Structure

```
.
├── controllers/
│   └── sp_adrc/                 # Smith-Predictor Active Disturbance Rejection Control (SP-ADRC) & digital twin scripts
├── docs/
│   ├── COMPREHENSIVE_SYSTEM_IDENTIFICATION_REPORT.pdf
│   ├── DIGITAL_TWIN_AND_CONTROL_OPTIMIZATION_GUIDE.md
│   └── evaluating the digital twin.pdf
├── experiments/
│   ├── angle_characterization/  # Angle-by-angle characterization CSVs & reports (0°–330°)
│   ├── ziegler_nichols/         # Ziegler-Nichols tuning docs, scripts, and logs
│   └── ziegler_nichols_without_Tff/  # Ziegler-Nichols tuning without feedforward torque
├── logs/
│   ├── ctc_validation/          # Computed Torque Control (CTC) hardware validation logs & summary reports
│   └── execution/               # Mode optimized/unoptimized execution logs
└── results/
    └── comparison_graphs/       # Position & torque comparison plots and metrics
```

## Key Components

- **System Identification & Digital Twin** (`docs/`, `controllers/sp_adrc/`): Comprehensive identification reports, digital twin simulation (`model2_actuator_simulation.py`, `advanced_robust_digital_twin.py`), and `master_digital_twin_model.json`.
- **Control Architectures**:
  - **SP-ADRC** (`controllers/sp_adrc/`): `sp_adrc_controller.py`, `adrc_ctrl.py`, hardware suite (`run_sp_adrc_hardware_suite.py`), and multi-payload benchmarks.
  - **CTC** (`logs/ctc_validation/`): Validation logs across positions, velocities, and heavy-payload (`5.25 kg`) / high-angle tests with summary reports.
  - **Ziegler-Nichols** (`experiments/ziegler_nichols/`, `experiments/ziegler_nichols_without_Tff/`): Tuning scripts, logs, and reports with and without torque feedforward (`Tff`).
- **Results** (`results/comparison_graphs/`): Position and torque comparison plots (`graph1`–`graph6`) and `comparison_metrics.json`.
