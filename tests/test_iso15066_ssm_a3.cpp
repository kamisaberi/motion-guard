// File: /home/kami/motion-guard/tests/test_iso15066_ssm_a3.cpp

#include "motion_guard/motion_guard.hpp"
#include <cmath>
#include <cstring>
#include <iostream>
#include <limits>
#include <vector>

#define REQUIRE(cond)                                                              \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::cerr << "[FAIL] Line " << __LINE__ << ": " #cond << std::endl;   \
            return 1;                                                              \
        }                                                                          \
    } while (0)

int main() {
    using motion_guard::GuardStatus;
    using motion_guard::MotionState;
    using motion_guard::defense::IsoTs15066SsmParams;
    using motion_guard::defense::MotionCbfGate;
    using motion_guard::defense::MotionCbfLimits;
    using motion_guard::protocols::ShmMotionFrame;
    using motion_guard::protocols::ShmMotionValidator;
    using motion_guard::protocols::SurgicalTsnFrame;
    using motion_guard::protocols::SurgicalTsnValidator;

    std::cout << "========================================================\n"
              << "  MOTION-GUARD PACKAGE A3 ISO/TS 15066 SSM TEST SUITE\n"
              << "========================================================\n";

    const MotionCbfLimits lim{850.0, 2.5, 120.0, 4.0};
    const IsoTs15066SsmParams ssm{};

    // 1. Human close -> protective stop (clamped speed == 0.0)
    const auto stop_res = MotionCbfGate::evaluate_ssm_clamp(0.30, 2.0, lim, ssm);
    REQUIRE(stop_res.safe_to_move == false);
    REQUIRE(stop_res.clamped_speed_mps == 0.0);

    // 2. Intermediate separation -> exact ISO/TS 15066 clamp (S_p <= S)
    const auto mid_res = MotionCbfGate::evaluate_ssm_clamp(0.80, 2.5, lim, ssm);
    REQUIRE(mid_res.safe_to_move == true);
    REQUIRE(mid_res.clamped_speed_mps > 0.0 && mid_res.clamped_speed_mps < 2.5);
    REQUIRE(mid_res.protective_distance_m <= 0.80 + 1e-9);

    // 3. Large separation -> capped strictly at max_velocity_mps
    const auto far_res = MotionCbfGate::evaluate_ssm_clamp(5.0, 4.0, lim, ssm);
    REQUIRE(far_res.clamped_speed_mps == lim.max_velocity_mps);

    // 4. NaN limits rejected cleanly
    MotionCbfLimits nan_lim = lim;
    nan_lim.max_velocity_mps = std::numeric_limits<double>::quiet_NaN();
    REQUIRE(MotionCbfGate::evaluate({100.0, 0.5, 0.0, 10.0}, nan_lim) == GuardStatus::REJECT_MALFORMED_FRAME);
    REQUIRE(MotionCbfGate::evaluate_ssm_clamp(1.5, 1.0, nan_lim, ssm).safe_to_move == false);

    // 5. Analytical Nagumo acceleration clamp restores PASS invariance
    MotionState unsafe_accel{120.0, 2.3, 3.0, 40.0};
    REQUIRE(MotionCbfGate::evaluate(unsafe_accel, lim) == GuardStatus::REJECT_CBF_BOUNDARY_BREACH);
    unsafe_accel.accel_mps2 = MotionCbfGate::clamp_safe_acceleration(unsafe_accel, lim);
    REQUIRE(MotionCbfGate::evaluate(unsafe_accel, lim) == GuardStatus::PASS);

    // 6. ShmRing rejects NaN accel_mps2
    ShmMotionFrame nan_shm{ShmMotionValidator::MAGIC_MOT1, 1, 1.0f, std::numeric_limits<float>::quiet_NaN(), 2.0f, 80.0f};
    std::vector<uint8_t> sbuf(sizeof(nan_shm));
    std::memcpy(sbuf.data(), &nan_shm, sizeof(nan_shm));
    REQUIRE(ShmMotionValidator::validate_slot(sbuf) == GuardStatus::REJECT_MALFORMED_FRAME);

    // 7. Surgical TSN rejects backward PTP timestamp & negative force spike
    SurgicalTsnValidator tsn;
    SurgicalTsnFrame tf{SurgicalTsnValidator::MAGIC_SURG, 1, 1'000'000ULL, 10.0f, 10.0f, 5.0f, 2.0f, 0.0f, 0.0f, 0.0f};
    std::vector<uint8_t> tbuf(sizeof(tf));
    std::memcpy(tbuf.data(), &tf, sizeof(tf));
    REQUIRE(tsn.validate_frame(tbuf, 10'000'000ULL) == GuardStatus::PASS);
    REQUIRE(tsn.validate_frame(tbuf, 9'000'000ULL) == GuardStatus::REJECT_TSN_JITTER_BREACH);

    tf.force_n = -12.0f;
    std::memcpy(tbuf.data(), &tf, sizeof(tf));
    REQUIRE(tsn.validate_frame(tbuf, 11'000'000ULL) == GuardStatus::REJECT_SURGICAL_KOZ_BREACH);

    std::cout << "[PASS] Package A3: ISO/TS 15066 SSM clamp, Nagumo accel clamp, ShmRing & TSN safety verified.\n";
    return 0;
}