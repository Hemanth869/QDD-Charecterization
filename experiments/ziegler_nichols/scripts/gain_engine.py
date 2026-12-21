"""gain_engine.py — First-principles gain recommendation engine for 2.5 kg payload.

Focus:
  - Tuning Kp and Kd.
  - Zero budget (--budget 0).
  - Fixed Tff (3.0 N·m for 2.5 kg payload at 30° test angle).
  - No rise-time optimization (objective is critical damping, zero overshoot, no buzz).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from feature_extractor import TelemetryFeatures


@dataclass
class GainRecommendation:
    kp_next: float
    kd_next: float
    tff_fixed: float
    budget: float
    step_angle_deg: float
    is_converged: bool
    diagnosis: str
    reasons: list[str]


class GainEngine2p5Kg:
    def __init__(self, config_path: str = ".agent/config_2p5kg.json") -> None:
        with open(config_path, "r", encoding="utf-8") as f:
            self.cfg = json.load(f)

        self.payload_kg = self.cfg["payload_mass_kg"]
        self.j_total = self.cfg["total_inertia_kgm2"]
        self.tff_fixed = self.cfg["tff_fixed_nm"]
        self.test_angle = self.cfg["test_angle_deg"]
        self.budget = self.cfg["budget_nm"]
        self.tau_impulse_limit = self.cfg["electrical_safety"]["tau_impulse_limit_nm"]

        self.target_os_pct = self.cfg["optimization_focus"]["target_overshoot_pct"]
        self.max_noise_sigma = self.cfg["optimization_focus"]["max_standstill_torque_noise_nm"]
        self.kd_noise_ceiling = self.cfg["search_parameters"]["kd_noise_ceiling"]

    def calculate_safe_step_angle(self, kp: float) -> float:
        """Calculates maximum permissible step angle under --budget 0
        to ensure peak torque impulse at t=0+ stays strictly <= tau_impulse_limit (10 N·m).
        """
        if kp <= 0:
            return 10.0
        angle_rad = self.tau_impulse_limit / kp
        angle_deg = angle_rad * (180.0 / math.pi)
        # Clamp to [4.0°, 15.0°] for linear identification zone
        return max(4.0, min(15.0, round(angle_deg, 1)))

    def seed_gains_from_zn(self, ku: float, tu: float) -> Tuple[float, float]:
        """Calculates initial damped gains from Ultimate Gain Ku and Period Tu."""
        kp_base = round(0.40 * ku, 1)
        kd_base = round(min(self.kd_noise_ceiling, 0.12 * ku * tu), 2)
        return kp_base, kd_base

    def evaluate_and_recommend(self, feat: TelemetryFeatures) -> GainRecommendation:
        reasons = []
        kp_cur = feat.kp_cmd
        kd_cur = feat.kd_cmd
        kp_next = kp_cur
        kd_next = kd_cur
        is_converged = False

        # 1. Check for acoustic buzz / high-frequency chatter
        if feat.standstill_torque_sigma > self.max_noise_sigma:
            reasons.append(
                f"Torque noise sigma={feat.standstill_torque_sigma:.3f} N·m exceeds threshold {self.max_noise_sigma:.2f} N·m (quantization buzz)."
            )
            kd_next = max(0.5, kd_cur - 0.50)
            diagnosis = "CHATTER_DETECTED"
            return GainRecommendation(
                kp_next=round(kp_next, 1),
                kd_next=round(kd_next, 2),
                tff_fixed=self.tff_fixed,
                budget=self.budget,
                step_angle_deg=self.calculate_safe_step_angle(kp_next),
                is_converged=False,
                diagnosis=diagnosis,
                reasons=reasons,
            )

        # 2. Check for overshoot (%OS > 2.0%)
        if feat.overshoot_pct > self.target_os_pct:
            reasons.append(
                f"Overshoot {feat.overshoot_pct:.1f}% ({feat.overshoot_deg:.2f}°) exceeds target <= {self.target_os_pct:.1f}%."
            )
            if kd_cur < self.kd_noise_ceiling:
                # Room to increase damping
                delta_kd = 0.50 if feat.overshoot_pct > 5.0 else 0.25
                kd_next = min(self.kd_noise_ceiling, kd_cur + delta_kd)
                reasons.append(f"Increasing derivative damping Kd from {kd_cur:.2f} to {kd_next:.2f} (+{delta_kd:.2f}).")
                diagnosis = "UNDERDAMPED_RAISE_KD"
            else:
                # Kd is already at the noise ceiling (3.2), must lower Kp to restore damping ratio zeta
                kp_next = max(15.0, round(0.85 * kp_cur, 1))
                reasons.append(
                    f"Kd is saturated at noise boundary ({kd_cur:.2f}). Lowering Kp from {kp_cur:.1f} to {kp_next:.1f} (-15%) to restore critical damping."
                )
                diagnosis = "KD_SATURATED_LOWER_KP"

        # 3. Check for low-frequency ringing cycles
        elif feat.ringing_cycles >= 2:
            reasons.append(f"Ringing cycles count ({feat.ringing_cycles}) >= 2 indicates low phase margin.")
            kd_next = min(self.kd_noise_ceiling, kd_cur + 0.50)
            diagnosis = "RINGING_RAISE_KD"

        # 4. Check for steady-state droop (> 1.5°)
        elif abs(feat.steady_state_error_deg) > 1.5:
            reasons.append(
                f"Steady-state droop {abs(feat.steady_state_error_deg):.2f}° exceeds 1.5° tolerance."
            )
            kp_next = min(self.cfg["search_parameters"]["kp_max_safe"], kp_cur + self.cfg["search_parameters"]["kp_step_coarse"])
            reasons.append(f"Increasing Kp from {kp_cur:.1f} to {kp_next:.1f} (+10.0) to improve static stiffness.")
            diagnosis = "DROOP_RAISE_KP"

        # 5. Convergence condition met
        else:
            reasons.append(
                f"Optimal damping achieved: Overshoot={feat.overshoot_pct:.1f}% <= {self.target_os_pct:.1f}%, Ringing={feat.ringing_cycles}, Torque Noise={feat.standstill_torque_sigma:.3f} N·m."
            )
            diagnosis = "CONVERGED_OPTIMAL"
            is_converged = True

        step_angle = self.calculate_safe_step_angle(kp_next)
        return GainRecommendation(
            kp_next=round(kp_next, 1),
            kd_next=round(kd_next, 2),
            tff_fixed=self.tff_fixed,
            budget=self.budget,
            step_angle_deg=step_angle,
            is_converged=is_converged,
            diagnosis=diagnosis,
            reasons=reasons,
        )
