// File: /home/kami/motion-guard/benchmarks/bench_apples_to_apples.cpp

#include "motion_guard/motion_guard.hpp"
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <linux/can.h>
#include <span>
#include <vector>

namespace {

inline void escape_u64(uint64_t val) noexcept {
    asm volatile("" : : "r"(val) : "memory");
}

// Minimal in-memory <linux/can.h> SocketCAN syntax/bounds parser (no ID whitelist, NaN, or envelope policy)
__attribute__((noinline)) uint8_t minimal_socketcan_parse(
    std::span<const uint8_t> raw,
    canid_t& out_id,
    float& out_steer,
    float& out_torque) noexcept
{
    if (raw.size() < sizeof(struct can_frame)) {
        return 1U;
    }
    struct can_frame cf{};
    std::memcpy(&cf, raw.data(), sizeof(cf));
    if ((cf.can_id & CAN_ERR_FLAG) != 0U || (cf.can_id & CAN_RTR_FLAG) != 0U || cf.len > CANFD_MAX_DLEN) {
        return 1U;
    }
    out_id = cf.can_id & CAN_EFF_MASK;
    if (cf.len >= 8U) {
        std::memcpy(&out_steer, &cf.data[0], sizeof(float));
        std::memcpy(&out_torque, &cf.data[4], sizeof(float));
    } else {
        out_steer = 0.0f;
        out_torque = 0.0f;
    }
    return 0U;
}

std::vector<uint8_t> make_can_raw(uint32_t raw_id, uint8_t dlc, float steer, float torque, size_t total_len = 16U) {
    std::vector<uint8_t> buf(total_len, 0U);
    if (total_len >= 16U) {
        std::memcpy(&buf[0], &raw_id, 4U);
        buf[4] = dlc;
        std::memcpy(&buf[8], &steer, 4U);
        std::memcpy(&buf[12], &torque, 4U);
    }
    return buf;
}

struct BenchStats {
    double wall_ms{0.0};
    double mean_ns{0.0};
    double mpps{0.0};
    double p50_ns{0.0};
    double p95_ns{0.0};
    double p99_ns{0.0};
    uint64_t rejects{0};
};

template <typename CorpusT, typename Fn>
BenchStats run_bench(const std::vector<CorpusT>& corpus, Fn&& fn) {
    constexpr size_t WARMUP = 10'000;
    constexpr size_t WALL_ITERS = 1'000'000;
    constexpr size_t PCT_ITERS = 100'000;
    const size_t n = corpus.size();

    for (size_t i = 0; i < WARMUP; ++i) {
        escape_u64(fn(corpus[i & (n - 1U)]));
    }

    uint64_t reject_cnt = 0;
    const auto t0 = std::chrono::steady_clock::now();
    for (size_t i = 0; i < WALL_ITERS; ++i) {
        const uint64_t r = fn(corpus[i & (n - 1U)]);
        if (r != 0ULL) {
            ++reject_cnt;
        }
        escape_u64(r);
    }
    const auto t1 = std::chrono::steady_clock::now();

    const double wall_ns = static_cast<double>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(t1 - t0).count());

    std::vector<double> samples;
    samples.reserve(PCT_ITERS);
    for (size_t i = 0; i < PCT_ITERS; ++i) {
        const uint64_t c0 = motion_guard::core::TscClock::rdtsc();
        const uint64_t r = fn(corpus[i & (n - 1U)]);
        const uint64_t c1 = motion_guard::core::TscClock::rdtsc();
        escape_u64(r);
        samples.push_back(motion_guard::core::TscClock::cycles_to_nanoseconds(c1 - c0));
    }
    std::sort(samples.begin(), samples.end());

    BenchStats st{};
    st.wall_ms = wall_ns / 1e6;
    st.mean_ns = wall_ns / static_cast<double>(WALL_ITERS);
    st.mpps = (static_cast<double>(WALL_ITERS) / (wall_ns / 1e9)) / 1e6;
    st.p50_ns = samples[(samples.size() * 50U) / 100U];
    st.p95_ns = samples[(samples.size() * 95U) / 100U];
    st.p99_ns = samples[(samples.size() * 99U) / 100U];
    st.rejects = reject_cnt;
    return st;
}

void print_row(const char* name, const BenchStats& st) {
    std::cout << "  " << std::left << std::setw(42) << name
              << std::right << std::fixed
              << std::setw(8) << std::setprecision(3) << st.wall_ms << " ms | "
              << std::setw(6) << std::setprecision(2) << st.mean_ns << " ns | "
              << std::setw(7) << std::setprecision(2) << st.mpps << " Mpps | "
              << std::setw(5) << std::setprecision(1) << st.p50_ns << " / "
              << std::setw(5) << std::setprecision(1) << st.p95_ns << " / "
              << std::setw(5) << std::setprecision(1) << st.p99_ns << " ns | "
              << "rej=" << st.rejects << "\n";
}

} // namespace

int main() {
    using motion_guard::GuardStatus;
    using motion_guard::MotionState;
    using motion_guard::defense::MotionCbfGate;
    using motion_guard::defense::MotionCbfLimits;
    using motion_guard::pipeline::GuardEngine;
    using motion_guard::protocols::CanFdBusValidator;

    motion_guard::core::TscClock::calibrate();
    const float qnan = std::numeric_limits<float>::quiet_NaN();

    // 16-frame SocketCAN / CAN-FD mixed corpus
    const std::vector<std::vector<uint8_t>> can_corpus = {
        make_can_raw(0x120U, 8U,  10.0f,  85.0f),              // valid
        make_can_raw(0x240U, 8U, -12.5f, 110.0f),              // valid
        make_can_raw(0x300U, 8U,   0.0f,  25.0f),              // valid
        make_can_raw(0x450U, 4U,   0.0f,   0.0f),              // valid 4B DLC
        make_can_raw(0x050U, 8U,   5.0f,  40.0f),              // unauthorized ID (< 0x100)
        make_can_raw(0x700U, 8U,   5.0f,  40.0f),              // unauthorized ID (> 0x5FF)
        make_can_raw(0x200U, 8U,  45.0f,  50.0f),              // steer override (> 35 deg)
        make_can_raw(0x201U, 8U,  10.0f, 320.0f),              // torque override (> 250 Nm)
        make_can_raw(0x202U, 8U,  qnan,   50.0f),              // NaN steer payload
        make_can_raw(0x000U, 0U,   0.0f,   0.0f, 8U),          // truncated < 16B
        make_can_raw(0x180U, 8U,  15.0f, -90.0f),              // valid
        make_can_raw(0x280U, 8U, -20.0f, 180.0f),              // valid
        make_can_raw(0x380U, 8U,  22.0f, 200.0f),              // valid
        make_can_raw(0x500U, 8U,  -5.0f,  30.0f),              // valid
        make_can_raw(0x5FFU, 8U,  35.0f, 250.0f),              // valid boundary
        make_can_raw(0x100U, 8U, -35.0f,-250.0f)               // valid boundary
    };

    // 16-state MotionCBF mixed corpus (including Option A v==0.0 negative-accel boundary)
    const MotionCbfLimits cbf_lim{};
    const std::vector<MotionState> cbf_corpus = {
        { 100.0,  0.5,   0.5,  20.0}, // PASS
        {-200.0, -1.0,  -1.0, -30.0}, // PASS
        {   0.0,  0.0,  -5.0,   0.0}, // PASS (Option A |a| <= alpha*v_max = 10)
        {   0.0,  0.0, -50.0,  10.0}, // REJECT (Option A v==0 negative accel)
        { 120.0,  2.3,   3.0,  40.0}, // REJECT (Nagumo breach)
        { 900.0,  0.5,   0.0,  10.0}, // REJECT (pos > 850)
        { 100.0,  0.5,   0.0, 150.0}, // REJECT (torque > 120)
        { 400.0,  1.5,   1.0,  60.0}, // PASS
        {-400.0, -1.5,  -1.0, -60.0}, // PASS
        { 850.0,  2.5,   0.0, 120.0}, // PASS boundary
        {-850.0, -2.5,   0.0,-120.0}, // PASS boundary
        {   0.0,  0.0,  10.0,   0.0}, // PASS boundary
        {   0.0,  0.0, -10.0,   0.0}, // PASS boundary (Option A)
        { 250.0,  2.0,   1.5,  50.0}, // PASS
        {-250.0, -2.0,  -1.5, -50.0}, // PASS
        { 300.0,  2.6,   0.0,  20.0}  // REJECT (|v| > 2.5)
    };

    const auto sc_min = run_bench(can_corpus, [](const std::vector<uint8_t>& pkt) noexcept -> uint64_t {
        canid_t id = 0;
        float steer = 0.0f, torque = 0.0f;
        const uint8_t st = minimal_socketcan_parse(pkt, id, steer, torque);
        uint32_t bits = 0;
        std::memcpy(&bits, &steer, 4U);
        escape_u64(static_cast<uint64_t>(id) ^ bits);
        return static_cast<uint64_t>(st);
    });

    const auto can_val = run_bench(can_corpus, [](const std::vector<uint8_t>& pkt) noexcept -> uint64_t {
        const GuardStatus st = CanFdBusValidator::validate_frame(pkt);
        return (st == GuardStatus::PASS) ? 0ULL : static_cast<uint64_t>(st);
    });

    GuardEngine eng;
    const auto can_eng = run_bench(can_corpus, [&eng](const std::vector<uint8_t>& pkt) noexcept -> uint64_t {
        const GuardStatus st = eng.process_canfd(pkt);
        if (st != GuardStatus::PASS) {
            eng.reset_airgap();
            return static_cast<uint64_t>(st);
        }
        return 0ULL;
    });

    const auto cbf_eval = run_bench(cbf_corpus, [&cbf_lim](const MotionState& s) noexcept -> uint64_t {
        const GuardStatus st = MotionCbfGate::evaluate(s, cbf_lim);
        return (st == GuardStatus::PASS) ? 0ULL : static_cast<uint64_t>(st);
    });

    std::cout << "====================================================================================================\n";
    std::cout << "  MOTION-GUARD APPLES-TO-APPLES IN-MEMORY MICROBENCHMARK (1,000,000 MIXED CALLS @ -O3 -march=native)\n";
    std::cout << "  TSC Frequency: " << std::fixed << std::setprecision(3) << motion_guard::core::TscClock::ghz() << " GHz\n";
    std::cout << "  Note: Minimal SocketCAN uses <linux/can.h> struct can_frame syntax/bounds only;\n";
    std::cout << "        motion-guard enforces full ID whitelist, finiteness, Option A CBF & air-gap.\n";
    std::cout << "====================================================================================================\n";
    print_row("SocketCAN <linux/can.h> Minimal (noinline)", sc_min);
    print_row("motion-guard CanFdBusValidator::validate", can_val);
    print_row("motion-guard GuardEngine::process_canfd", can_eng);
    print_row("motion-guard MotionCbfGate::evaluate", cbf_eval);
    std::cout << "====================================================================================================\n";
    return 0;
}