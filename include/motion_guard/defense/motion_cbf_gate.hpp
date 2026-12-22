// File: /home/kami/motion-guard/include/motion_guard/defense/motion_cbf_gate.hpp

#pragma once

#include "motion_guard/core/types.hpp"

namespace motion_guard::defense {

struct MotionCbfLimits {
    double max_position_mm{850.0};
    double max_velocity_mps{2.5};
    double max_torque_nm{120.0};
    double nagumo_alpha{4.0};
};

// ISO/TS 15066 Speed & Separation Monitoring (SSM) parameters
struct IsoTs15066SsmParams {
    double human_speed_mps{1.6};      // Standard v_h (ISO/TS 15066 default: 1.6 m/s)
    double reaction_time_s{0.05};     // Controller + sensing latency T_r
    double stopping_time_s{0.10};     // Robot braking time T_s
    double max_braking_mps2{5.0};     // Conservative braking deceleration a_s (> 0)
    double safety_margin_m{0.25};     // Combined intrusion + uncertainty (C + Z_d + Z_r)
};

struct SsmClampResult {
    bool   safe_to_move{false};
    double commanded_speed_mps{0.0};
    double clamped_speed_mps{0.0};
    double max_ssm_speed_mps{0.0};
    double effective_clearance_m{0.0};
    double protective_distance_m{0.0};
};

class MotionCbfGate {
public:
    /// Enforces Nagumo CBF forward invariance: h_v(x) = v_max - |v| >= 0 and dh/dt + alpha*h >= 0
    [[nodiscard]] static GuardStatus evaluate(
        const MotionState& state,
        const MotionCbfLimits& limits = {}) noexcept;

    /// Purely additive analytical ISO/TS 15066 SSM velocity clamp (zero heap allocation)
    [[nodiscard]] static SsmClampResult evaluate_ssm_clamp(
        double separation_distance_m,
        double commanded_speed_mps,
        const MotionCbfLimits& limits = {},
        const IsoTs15066SsmParams& ssm = {}) noexcept;

    /// Purely additive closed-form Nagumo safe acceleration clamp enforcing h_v_dot + alpha*h_v >= 0
    [[nodiscard]] static double clamp_safe_acceleration(
        const MotionState& state,
        const MotionCbfLimits& limits = {}) noexcept;
};

} // namespace motion_guard::defense