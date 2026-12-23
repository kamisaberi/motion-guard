// File: /home/kami/motion-guard/tests/test_century_dispatch.cpp

#include "sentinel/sdk/abi.hpp"
#include <array>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <dlfcn.h>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <vector>

#define REQUIRE(cond)                                                            \
    do {                                                                         \
        if (!(cond)) {                                                           \
            std::cerr << "[FAIL] Line " << __LINE__ << ": " #cond << std::endl;  \
            return 1;                                                            \
        }                                                                        \
    } while (0)

namespace {
constexpr uint32_t kCartMagic = 0x54524143U;

std::vector<uint8_t> make_cart_frame(uint16_t pillar_id,
                                     std::initializer_list<double> params,
                                     uint32_t declared_count = 0xFFFFFFFFU) {
    const uint32_t actual = static_cast<uint32_t>(params.size());
    const uint32_t hdr_count = (declared_count == 0xFFFFFFFFU) ? actual : declared_count;
    std::vector<uint8_t> buf(12U + static_cast<size_t>(actual) * sizeof(double), 0U);
    std::memcpy(buf.data(), &kCartMagic, 4U);
    std::memcpy(buf.data() + 4U, &pillar_id, 2U);
    std::memcpy(buf.data() + 8U, &hdr_count, 4U);
    size_t off = 12U;
    for (double v : params) {
        std::memcpy(buf.data() + off, &v, sizeof(double));
        off += sizeof(double);
    }
    return buf;
}

SentinelRawPacket wrap_pkt(const uint8_t* data, size_t len) {
    return SentinelRawPacket{data, len, 0ULL, 0U, 0x0800U, 0U, 0U};
}
} // namespace

int main() {
    void* handle = dlopen(SENTINEL_PLUGIN_PATH, RTLD_NOW | RTLD_LOCAL);
    REQUIRE(handle != nullptr);

    using GetDescFn = const SentinelPluginDescriptor* (*)();
    auto get_desc = reinterpret_cast<GetDescFn>(dlsym(handle, "sentinel_plugin_get_descriptor"));
    REQUIRE(get_desc != nullptr);
    const SentinelPluginDescriptor* desc = get_desc();
    REQUIRE(desc != nullptr && desc->magic == SENTINEL_SDK_MAGIC);
    REQUIRE(desc->init_fn(nullptr) == 0);

    const double qnan = std::numeric_limits<double>::quiet_NaN();

    // 1. Owned P25 pass (score == 0)
    auto p25_ok = make_cart_frame(25U, {500.0, 20.0});
    const SentinelRawPacket pkt25_ok = wrap_pkt(p25_ok.data(), p25_ok.size());
    const auto res25_ok = desc->dissect_fn(&pkt25_ok);
    REQUIRE(res25_ok.verdict == SENTINEL_VERDICT_PASS && res25_ok.threat_score == 0U);

    // 2. Owned breach, NaN, and insufficient params fail closed with rule_id == 25
    auto p25_bad = make_cart_frame(25U, {100.0, 20.0});
    const SentinelRawPacket pkt25_bad = wrap_pkt(p25_bad.data(), p25_bad.size());
    const auto res25_bad = desc->dissect_fn(&pkt25_bad);
    REQUIRE(res25_bad.verdict == SENTINEL_VERDICT_KERNEL_DROP && res25_bad.rule_id == 25U);

    auto p25_nan = make_cart_frame(25U, {qnan, 20.0});
    const SentinelRawPacket pkt25_nan = wrap_pkt(p25_nan.data(), p25_nan.size());
    const auto res25_nan = desc->dissect_fn(&pkt25_nan);
    REQUIRE(res25_nan.verdict == SENTINEL_VERDICT_KERNEL_DROP && res25_nan.rule_id == 25U);

    auto p25_short = make_cart_frame(25U, {500.0});
    const SentinelRawPacket pkt25_short = wrap_pkt(p25_short.data(), p25_short.size());
    const auto res25_short = desc->dissect_fn(&pkt25_short);
    REQUIRE(res25_short.verdict == SENTINEL_VERDICT_KERNEL_DROP && res25_short.rule_id == 25U);

    // 3. Foreign CART pillars pass through silently
    for (const auto& foreign : {make_cart_frame(41U, {8.5, 0.01, 1.0}),
                                make_cart_frame(92U, {-5.0})}) {
        const SentinelRawPacket pf = wrap_pkt(foreign.data(), foreign.size());
        REQUIRE(desc->dissect_fn(&pf).verdict == SENTINEL_VERDICT_PASS);
    }

    // 4. Malformed CART frames fail closed
    const std::array<uint8_t, 4> trunc_cart = {0x43, 0x41, 0x52, 0x54};
    const SentinelRawPacket pt = wrap_pkt(trunc_cart.data(), trunc_cart.size());
    REQUIRE(desc->dissect_fn(&pt).verdict == SENTINEL_VERDICT_KERNEL_DROP);

    auto id_zero = make_cart_frame(0U, {1.0});
    const SentinelRawPacket pz = wrap_pkt(id_zero.data(), id_zero.size());
    REQUIRE(desc->dissect_fn(&pz).verdict == SENTINEL_VERDICT_KERNEL_DROP);

    auto id_101 = make_cart_frame(101U, {1.0});
    const SentinelRawPacket p101 = wrap_pkt(id_101.data(), id_101.size());
    REQUIRE(desc->dissect_fn(&p101).verdict == SENTINEL_VERDICT_KERNEL_DROP);

    auto cnt_9 = make_cart_frame(25U, {1.0}, 9U);
    const SentinelRawPacket pc9 = wrap_pkt(cnt_9.data(), cnt_9.size());
    REQUIRE(desc->dissect_fn(&pc9).verdict == SENTINEL_VERDICT_KERNEL_DROP);

    auto short_payload = make_cart_frame(25U, {500.0}, 2U);
    const SentinelRawPacket psp = wrap_pkt(short_payload.data(), short_payload.size());
    REQUIRE(desc->dissect_fn(&psp).verdict == SENTINEL_VERDICT_KERNEL_DROP);

    // 5. < 120 ns SLA benchmark over 100,000 frames
    constexpr int kIters = 100000;
    uint32_t sink = 0U;
    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kIters; ++i) {
        sink += static_cast<uint32_t>(desc->dissect_fn(&pkt25_ok).verdict);
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double mean_ns = std::chrono::duration<double, std::nano>(t1 - t0).count() / static_cast<double>(kIters);

    std::cout << "[motion-guard] Century P25 dispatch mean: " << mean_ns << " ns/frame (sink=" << sink << ")\n";
    REQUIRE(sink == 0U && mean_ns < 120.0);

    desc->shutdown_fn();
    dlclose(handle);
    return 0;
}
