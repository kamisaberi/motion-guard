// File: /home/kami/motion-guard/tools/aryo_motion/main.cpp

#include "motion_guard/motion_guard.hpp"
#include "century/industrial_rk4_twins.hpp"
#include "xinfer/engine.hpp"

#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <sentinel/fs/PathResolver.hpp>
#include <string>
#include <vector>

static void print_help()
{
    std::cout << R"(================================================================================
ARYO MOTION: ROBOTICS, CAN-FD, ETHERCAT & NAGUMO CBF SAFETY (motion-guard)
================================================================================
Usage:
  aryo motion <action>

Actions:
  bench            Run 100,000-sample EtherCAT/CAN-FD benchmark (< 120 ns)
  verify-ethercat  Verify Non-IP L2 EtherCAT (0x88A4) joint surge clamp
  verify-can       Verify SocketCAN / CAN-FD steering & torque override block
  verify-shm       Verify POSIX ShmRing AMR obstacle & brake thermal guard
  verify-cbf       Verify Nagumo CBF forward invariance safety barrier
  verify-century   Verify P25 ETCS braking & P89 Maglev dq-phase RK4 twins
  verify-onnx      Run live xInfer/OpenVINO RMSE verification on Motion L3 ONNX models
  airgap-status    Inspect real-time motion air-gap latch state
  cobot-up         Deploy robotics_can_ethercat_grid simulation mesh
  cobot-down       Teardown robotics_can_ethercat_grid simulation mesh
  cobot-status     Show running robotics_can_ethercat_grid containers
  --plugin-desc    Print single-line extension metadata for master CLI
)" << std::endl;
}

static std::string locate_scenario_engine()
{
    namespace fs = std::filesystem;
    if (const char *m_root = std::getenv("MATRIX_ROOT"); m_root && *m_root)
    {
        fs::path p = fs::path(m_root) / "tools" / "scenario_engine.py";
        if (fs::exists(p))
            return p.string();
    }
    if (const char *home = std::getenv("HOME"); home && *home)
    {
        fs::path p = fs::path(home) / "sentinel-matrix" / "tools" / "scenario_engine.py";
        if (fs::exists(p))
            return p.string();
    }
    if (fs::exists("/opt/sentinel-matrix/tools/scenario_engine.py"))
        return "/opt/sentinel-matrix/tools/scenario_engine.py";
    return "scenario_engine.py";
}

static std::string resolve_cartridge_scenario(const std::string &cartridge, const std::string &slug)
{
    namespace fs = std::filesystem;
    fs::path cat_dir = sentinel::fs::PathResolver::resolve_dir(sentinel::fs::ObjectClass::ScenarioCatalog) / slug;
    if (fs::exists(cat_dir))
        return cat_dir.string();

    fs::path pack_dir = sentinel::fs::PathResolver::resolve_pack_uri("pack://" + cartridge + "/scenarios/" + slug);
    if (fs::exists(pack_dir))
        return pack_dir.string();

    return slug;
}

static bool verify_onnx_ae_model(const std::string &filename, float freq)
{
    namespace fs = std::filesystem;
    fs::path model_path = sentinel::fs::PathResolver::resolve_dir(sentinel::fs::ObjectClass::ModelCalibrated) / filename;
    if (!fs::exists(model_path))
    {
        model_path = fs::path("/home/kami/.sentinel/models/calibrated") / filename;
    }
    if (!fs::exists(model_path))
    {
        std::cerr << "[-] Missing L3 ONNX model: " << model_path << "\n";
        return false;
    }

    try
    {
        xinfer::Engine engine(xinfer::Target::OpenVINO);
        engine.load_model(model_path.string());
        const auto in_names = engine.input_names();
        const auto out_names = engine.output_names();
        if (in_names.empty() || out_names.empty()) return false;

        xinfer::Tensor &in_t = engine.get_input_tensor(in_names.front());
        xinfer::Tensor &out_t = engine.get_output_tensor(out_names.front());
        if (in_t.element_count() != 32 || out_t.element_count() != 32) return false;

        auto eval_rmse = [&](bool fault) -> float {
            std::vector<float> sample(32, 0.0f);
            constexpr float kTwoPi = 6.28318530718f;
            for (size_t i = 0; i < 32; ++i)
            {
                const float u = static_cast<float>(i) / 32.0f;
                sample[i] = 0.85f * std::sin(kTwoPi * freq * u) + 0.30f * std::cos(2.0f * kTwoPi * freq * u);
                if (fault && i >= 6 && i < 20) sample[i] += 1.8f;
            }
            if (float *dst = in_t.data<float>())
            {
                for (size_t i = 0; i < 32; ++i) dst[i] = sample[i];
            }
            else
            {
                in_t.copy_from_host(sample.data(), sample.size() * sizeof(float));
            }
            engine.infer();
            const float *recon = out_t.data<const float>();
            if (!recon) return -1.0f;
            double mse = 0.0;
            for (size_t i = 0; i < 32; ++i)
            {
                const double d = static_cast<double>(sample[i]) - static_cast<double>(recon[i]);
                mse += d * d;
            }
            return static_cast<float>(std::sqrt(mse / 32.0));
        };

        const float rmse_clean = eval_rmse(false);
        const float rmse_fault = eval_rmse(true);
        const bool ok = (std::isfinite(rmse_clean) && std::isfinite(rmse_fault) &&
                         rmse_clean >= 0.0f && rmse_clean < 0.35f &&
                         rmse_fault > rmse_clean * 1.5f);
        std::cout << "[aryo-motion] ONNX " << filename
                  << " | rmse_clean=" << rmse_clean
                  << " rmse_fault=" << rmse_fault
                  << " -> " << (ok ? "PASS" : "FAIL") << "\n";
        return ok;
    }
    catch (const std::exception &ex)
    {
        std::cerr << "[-] xInfer OpenVINO error on " << filename << ": " << ex.what() << "\n";
        return false;
    }
}

int main(int argc, char *argv[])
{
    if (argc < 2)
    {
        print_help();
        return 0;
    }

    const std::string action = argv[1];

    if (action == "--plugin-desc")
    {
        std::cout << "[ext. motion]           aryo motion (bench, verify-ethercat, verify-can, verify-shm, cobot-up) [Robotics & CAN-FD Guard]";
        return 0;
    }

    if (action == "-h" || action == "--help" || action == "help")
    {
        print_help();
        return 0;
    }

    if (action == "cobot-up")
    {
        const std::string cmd = "python3 \"" + locate_scenario_engine() + "\" load \"" +
                                resolve_cartridge_scenario("motion-guard", "robotics_can_ethercat_grid") + "\"";
        return std::system(cmd.c_str());
    }
    if (action == "cobot-down")
    {
        const std::string cmd = "python3 \"" + locate_scenario_engine() + "\" down --name robotics_can_ethercat_grid";
        return std::system(cmd.c_str());
    }
    if (action == "cobot-status")
    {
        const std::string cmd = "python3 \"" + locate_scenario_engine() + "\" status --name robotics_can_ethercat_grid";
        return std::system(cmd.c_str());
    }

    if (action == "verify-century")
    {
        using namespace sentinel::century::twins;
        bool p25_nom = true, p25_flt = false;
        bool p89_nom = true, p89_flt = false;

        const bool ok =
            simulate_p25_etcs(1000.0, 2.0, p25_nom) && !p25_nom &&
            simulate_p25_etcs(5.0, 0.5, p25_flt) && p25_flt &&
            simulate_p89_maglev(0.2, p89_nom) && !p89_nom &&
            simulate_p89_maglev(45.0, p89_flt) && p89_flt;

        std::cout << "[aryo-motion] Century RK4 Twins (P25/P89): " << (ok ? "PASS" : "FAIL") << "\n";
        return ok ? 0 : 1;
    }

    if (action == "verify-onnx")
    {
        struct Spec { const char *name; float freq; };
        const Spec specs[] = {
            {"port_gantry_ae.onnx", 2.0f},
            {"p25_cobot_kinematics_ae.onnx", 2.05f},
            {"p89_surgical_clamp_ae.onnx", 2.15f},
        };
        bool all_ok = true;
        for (const auto &s : specs)
        {
            if (!verify_onnx_ae_model(s.name, s.freq)) all_ok = false;
        }
        return all_ok ? 0 : 1;
    }

    motion_guard::core::TscClock::calibrate();
    motion_guard::pipeline::GuardEngine engine;

    if (action == "bench")
    {
        constexpr size_t ITERATIONS = 100'000;
        std::vector<double> lat_ns;
        lat_ns.reserve(ITERATIONS);

        std::vector<uint8_t> ecat(24, 0);
        const uint16_t hdr = static_cast<uint16_t>((1U << 12) | 22U);
        std::memcpy(&ecat[0], &hdr, 2);
        float accel = 4.2f, radius = 320.0f;
        std::memcpy(&ecat[12], &accel, 4);
        std::memcpy(&ecat[16], &radius, 4);
        uint16_t wkc = 1;
        std::memcpy(&ecat[20], &wkc, 2);

        for (size_t i = 0; i < ITERATIONS; ++i)
        {
            const uint64_t t0 = motion_guard::core::TscClock::rdtsc();
            const auto st = engine.process_ethercat_l2(ecat);
            const uint64_t t1 = motion_guard::core::TscClock::rdtsc();
            if (st == motion_guard::GuardStatus::PASS)
            {
                lat_ns.push_back(motion_guard::core::TscClock::cycles_to_nanoseconds(t1 - t0));
            }
        }
        double total = 0.0;
        for (double v : lat_ns)
            total += v;
        std::cout << "[aryo-motion] Mean Latency (100k EtherCAT frames): " << (total / lat_ns.size()) << " ns\n";
        return 0;
    }

    if (action == "verify-ethercat")
    {
        std::vector<uint8_t> ecat(24, 0);
        const uint16_t hdr = static_cast<uint16_t>((1U << 12) | 22U);
        std::memcpy(&ecat[0], &hdr, 2);
        float accel = 48.0f, radius = 320.0f;
        std::memcpy(&ecat[12], &accel, 4);
        std::memcpy(&ecat[16], &radius, 4);
        uint16_t wkc = 1;
        std::memcpy(&ecat[20], &wkc, 2);
        const auto st = engine.process_ethercat_l2(ecat);
        std::cout << "[aryo-motion] EtherCAT Joint Surge: " << motion_guard::status_to_string(st) << "\n";
        return (st == motion_guard::GuardStatus::REJECT_ETHERCAT_JOINT_SURGE) ? 0 : 1;
    }

    if (action == "verify-can")
    {
        std::vector<uint8_t> can(16, 0);
        uint32_t cid = 0x201;
        std::memcpy(&can[0], &cid, 4);
        can[4] = 8;
        float steer = 68.0f, torque = 120.0f;
        std::memcpy(&can[8], &steer, 4);
        std::memcpy(&can[12], &torque, 4);
        const auto st = engine.process_canfd(can);
        std::cout << "[aryo-motion] CAN-FD Steer Override: " << motion_guard::status_to_string(st) << "\n";
        return (st == motion_guard::GuardStatus::REJECT_CAN_ACTUATOR_OVERRIDE) ? 0 : 1;
    }

    if (action == "verify-shm")
    {
        motion_guard::protocols::ShmMotionFrame f{motion_guard::protocols::ShmMotionValidator::MAGIC_MOT1, 1, 4.5f, 0.2f, 0.18f, 90.0f};
        std::vector<uint8_t> buf(sizeof(f));
        std::memcpy(buf.data(), &f, sizeof(f));
        const auto st = engine.process_shm_motion(buf);
        std::cout << "[aryo-motion] ShmRing Obstacle Stop: " << motion_guard::status_to_string(st) << "\n";
        return (st == motion_guard::GuardStatus::REJECT_SHM_OBSTACLE_COLLISION) ? 0 : 1;
    }

    if (action == "verify-cbf")
    {
        const motion_guard::MotionState ms{200.0, 2.3, 3.0, 50.0};
        const auto st = engine.process_motion_cbf(ms);
        std::cout << "[aryo-motion] Nagumo CBF Violation: " << motion_guard::status_to_string(st) << "\n";
        return (st == motion_guard::GuardStatus::REJECT_CBF_BOUNDARY_BREACH) ? 0 : 1;
    }

    if (action == "airgap-status")
    {
        std::cout << "[aryo-motion] Motion Air-Gap Tripped: " << (engine.is_airgap_tripped() ? "YES" : "NO") << "\n";
        return 0;
    }

    std::cerr << "[-] Unknown action: " << action << "\n";
    return 1;
}