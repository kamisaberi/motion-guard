// File: /home/kami/motion-guard/src/defense/motion_cbf_gate.cpp

#include "motion_guard/defense/motion_cbf_gate.hpp"
#include <algorithm>
#include <cmath>

namespace motion_guard::defense {

namespace {
    inline bool limits_valid(const MotionCbfLimits& l) noexcept {
        return std::isfinite(l.max_position_mm) && l.max_position_mm > 0.0 &&
               std::isfinite(l.max_velocity_mps) && l.max_velocity_mps > 0.0 &&
               std::isfinite(l.max_torque_nm) && l.max_torque_nm > 0.0 &&
               std::isfinite(l.nagumo_alpha) && l.nagumo_alpha >= 0.0;
    }

    inline bool ssm_valid(const IsoTs15066SsmParams& s) noexcept {
        return std::isfinite(s.human_speed_mps) && s.human_speed_mps >= 0.0 &&
               std::isfinite(s.reaction_time_s) && s.reaction_time_s >= 0.0 &&
               std::isfinite(s.stopping_time_s) && s.stopping_time_s >= 0.0 &&
               std::isfinite(s.max_braking_mps2) && s.max_braking_mps2 > 0.0 &&
               std::isfinite(s.safety_margin_m) && s.safety_margin_m >= 0.0;
    }
} // namespace

GuardStatus MotionCbfGate::evaluate(
    const MotionState& state,
    const MotionCbfLimits& limits) noexcept
{
    if (!limits_valid(limits) ||
        !std::isfinite(state.position_mm) || !std::isfinite(state.velocity_mps) ||
        !std::isfinite(state.accel_mps2) || !std::isfinite(state.torque_nm)) {
        return GuardStatus::REJECT_MALFORMED_FRAME;
    }

    if (std::abs(state.position_mm) > limits.max_position_mm ||
        std::abs(state.torque_nm) > limits.max_torque_nm) {
        return GuardStatus::REJECT_CBF_BOUNDARY_BREACH;
    }

    const double h_v = limits.max_velocity_mps - std::abs(state.velocity_mps);
    if (h_v < 0.0) {
        return GuardStatus::REJECT_CBF_BOUNDARY_BREACH;
    }

    // Clarke-subdifferential Nagumo derivative: at v == 0, dh_v/dt = -|accel|.
    const double h_v_dot = (state.velocity_mps > 0.0)
                               ? -state.accel_mps2
                               : ((state.velocity_mps < 0.0)
                                      ? state.accel_mps2
                                      : -std::abs(state.accel_mps2));

    if ((h_v_dot + limits.nagumo_alpha * h_v) < 0.0) {
        return GuardStatus::REJECT_CBF_BOUNDARY_BREACH;
    }

    return GuardStatus::PASS;
}

SsmClampResult MotionCbfGate::evaluate_ssm_clamp(
    double separation_distance_m,
    double commanded_speed_mps,
    const MotionCbfLimits& limits,
    const IsoTs15066SsmParams& ssm) noexcept
{
    SsmClampResult res{};
    if (!limits_valid(limits) || !ssm_valid(ssm) ||
        !std::isfinite(separation_distance_m) || !std::isfinite(commanded_speed_mps)) {
        return res;
    }

    res.commanded_speed_mps = std::abs(commanded_speed_mps);
    const double human_term = ssm.human_speed_mps * (ssm.reaction_time_s + ssm.stopping_time_s);
    res.effective_clearance_m = separation_distance_m - human_term - ssm.safety_margin_m;

    if (res.effective_clearance_m <= 0.0) {
        res.safe_to_move = false;
        res.max_ssm_speed_mps = 0.0;
        res.clamped_speed_mps = 0.0;
        res.protective_distance_m = human_term + ssm.safety_margin_m;
        return res;
    }

    // Invert ISO/TS 15066: v^2 / (2*a_s) + T_r * v <= effective_clearance_m
    const double disc = (ssm.reaction_time_s * ssm.reaction_time_s) +
                        (2.0 * res.effective_clearance_m / ssm.max_braking_mps2);
    const double v_ssm = ssm.max_braking_mps2 * (-ssm.reaction_time_s + std::sqrt(std::max(0.0, disc)));

    res.max_ssm_speed_mps = std::clamp(v_ssm, 0.0, limits.max_velocity_mps);
    res.clamped_speed_mps = std::min(res.commanded_speed_mps, res.max_ssm_speed_mps);
    res.safe_to_move = (res.clamped_speed_mps > 0.0);

    const double v_cl = res.clamped_speed_mps;
    res.protective_distance_m = human_term + (v_cl * ssm.reaction_time_s) +
                                ((v_cl * v_cl) / (2.0 * ssm.max_braking_mps2)) +
                                ssm.safety_margin_m;
    return res;
}

double MotionCbfGate::clamp_safe_acceleration(
    const MotionState& state,
    const MotionCbfLimits& limits) noexcept
{
    if (!limits_valid(limits) || !std::isfinite(state.velocity_mps) || !std::isfinite(state.accel_mps2)) {
        return 0.0;
    }

    const double h_v = limits.max_velocity_mps - std::abs(state.velocity_mps);
    const double max_outward_accel = limits.nagumo_alpha * h_v;
    if (state.velocity_mps > 0.0) {
        return std::min(state.accel_mps2, max_outward_accel);
    }
    if (state.velocity_mps < 0.0) {
        return std::max(state.accel_mps2, -max_outward_accel);
    }
    const double sym_limit = std::max(0.0, max_outward_accel);
    return std::clamp(state.accel_mps2, -sym_limit, sym_limit);
}

} // namespace motion_guard::defense