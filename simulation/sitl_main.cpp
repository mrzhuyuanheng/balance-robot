#include "sitl_harness.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace robot;
using namespace robot::sim;

namespace
{
struct ScenarioRun
{
    const char *id = "";
    const char *title = "";
    std::vector<SitlFrame> frames;
    std::vector<std::uint8_t> binary_wire;
};

void tune_pid_defaults(SitlHarness &sitl)
{
    for (const char *cmd : {"set torque_limit 0.12", "set max_tilt 0.65", "set max_pitch 0.25",
                            "set max_i_pitch 0.10", "set pitch_kp 0.48", "set pitch_kd 0.042",
                            "set speed_kp 0.18", "set speed_ki 0.05", "set yaw_kp 0.030"})
    {
        sitl.send_command(cmd);
    }
}

ScenarioRun run_pid_disturbance()
{
    SitlHarness sitl(StrategyKind::Pid);
    sitl.plant().reset(0.10472, true); // +6 deg kickstand
    sitl.send_command("calibrate");
    sitl.advance_ms(850, 0, false);
    tune_pid_defaults(sitl);
    sitl.plant().release_hold();
    sitl.send_command("arm");
    sitl.advance_ms(2000, 0, true);
    sitl.advance_ms(60, 0.065, true);
    sitl.advance_ms(3940, 0, true);
    return {"pid_disturbance", "PID: +6deg 起立与外力脉冲恢复", sitl.frames(), {}};
}

ScenarioRun run_lqr_origin()
{
    SitlHarness sitl(StrategyKind::Lqr);
    sitl.plant().reset(0.10472, true); // +6 deg kickstand
    sitl.send_command("calibrate");
    sitl.advance_ms(850, 0, false);
    const auto k = design_discrete_lqr(sitl.plant().params(), 0.005f);
    sitl.send_command("set torque_limit 0.12");
    sitl.send_command("set max_tilt 0.65");
    sitl.send_command("set yaw_kp 0.030");
    char cmd[64];
    for (unsigned i = 0; i < 4; ++i)
    {
        std::snprintf(cmd, sizeof(cmd), "set lqr_k%u %.6f", i, static_cast<double>(k[i]));
        sitl.send_command(cmd);
    }
    sitl.plant().release_hold();
    sitl.send_command("telemetry binary");
    sitl.send_command("arm");
    sitl.advance_ms(2000, 0, true);
    sitl.advance_ms(60, 0.065, true);
    sitl.advance_ms(3940, 0, true);
    return {"lqr_origin", "LQR: +6deg 起立、抗扰与位置回归原点", sitl.frames(), sitl.binary_wire()};
}

ScenarioRun run_pid_drive_turn()
{
    SitlHarness sitl(StrategyKind::Pid);
    sitl.plant().reset(0.0, true);
    sitl.send_command("calibrate");
    sitl.advance_ms(850, 0, false);
    tune_pid_defaults(sitl);
    sitl.plant().release_hold();
    sitl.send_command("arm");
    sitl.send_command("acquire");
    sitl.advance_ms(400, 0, true);
    for (unsigned step = 0; step < 4; ++step)
    {
        sitl.send_command("drive 0.22 0.60");
        sitl.advance_ms(500, 0, true);
    }
    sitl.send_command("stop");
    sitl.advance_ms(2600, 0, true);
    return {"pid_drive_turn", "PID: 弧线行驶 (0.22 m/s, 0.60 rad/s) 与停车", sitl.frames(), {}};
}

ScenarioRun run_tilt_cutoff()
{
    SitlHarness sitl(StrategyKind::Pid);
    sitl.plant().reset(0.0, true);
    sitl.send_command("calibrate");
    sitl.advance_ms(850, 0, false);
    tune_pid_defaults(sitl);
    sitl.plant().release_hold();
    sitl.send_command("arm");
    sitl.advance_ms(800, 0, true);
    sitl.advance_ms(350, 0.45, true);
    sitl.advance_ms(850, 0, true);
    return {"tilt_cutoff", "安全保护: 强外力击倒触发 Fault::Tilt 自动切输出", sitl.frames(), {}};
}

struct StudyMetrics
{
    bool survived = false;
    Mode final_mode = Mode::Boot;
    Fault final_fault = Fault::None;
    float peak_pitch_deg = 0;
    float settle_pitch_deg = 0;
    float peak_torque_mnm = 0;
    float peak_wheel_radps = 0;
    float final_v_mps = 0;
};

StudyMetrics evaluate_case(StrategyKind kind, const PlantParams &params, float torque_limit_nm,
                           float max_tilt_rad, float pitch_offset_rad,
                           const std::array<float, 4> &lqr_k, bool with_disturbance)
{
    SitlHarness sitl(kind, params);
    sitl.plant().reset(0.10472, true); // +6 deg release lean
    sitl.send_command("calibrate");
    sitl.advance_ms(850, 0, false);

    char cmd[64];
    std::snprintf(cmd, sizeof(cmd), "set torque_limit %.4f", static_cast<double>(torque_limit_nm));
    sitl.send_command(cmd);
    std::snprintf(cmd, sizeof(cmd), "set max_tilt %.4f", static_cast<double>(max_tilt_rad));
    sitl.send_command(cmd);
    std::snprintf(cmd, sizeof(cmd), "set pitch_offset %.4f", static_cast<double>(pitch_offset_rad));
    sitl.send_command(cmd);
    sitl.send_command("set yaw_kp 0.025");

    if (kind == StrategyKind::Pid)
    {
        for (const char *c : {"set max_pitch 0.20", "set max_i_pitch 0.08", "set pitch_kp 0.42",
                              "set pitch_kd 0.038", "set speed_kp 0.14", "set speed_ki 0.04"})
        {
            sitl.send_command(c);
        }
    }
    else
    {
        for (unsigned i = 0; i < 4; ++i)
        {
            std::snprintf(cmd, sizeof(cmd), "set lqr_k%u %.6f", i, static_cast<double>(lqr_k[i]));
            sitl.send_command(cmd);
        }
    }

    sitl.plant().release_hold();
    sitl.send_command("arm");
    sitl.advance_ms(2000, 0, true);
    if (with_disturbance)
    {
        sitl.advance_ms(60, 0.035, true);
        sitl.advance_ms(3940, 0, true);
    }
    else
    {
        sitl.advance_ms(3000, 0, true);
    }

    StudyMetrics m;
    const auto snap = sitl.snapshot();
    m.final_mode = snap.mode;
    m.final_fault = snap.fault;
    m.survived = (snap.mode == Mode::Balancing && snap.fault == Fault::None);
    m.final_v_mps = static_cast<float>(sitl.plant().state().v_mps);
    constexpr float kRadToDeg = 180.0f / 3.14159265358979323846f;
    for (const auto &f : sitl.frames())
    {
        m.peak_pitch_deg = std::max(m.peak_pitch_deg, std::fabs(f.true_pitch_rad) * kRadToDeg);
        const float tq = std::max(std::fabs(f.left_torque_nm), std::fabs(f.right_torque_nm));
        m.peak_torque_mnm = std::max(m.peak_torque_mnm, tq * 1000.0f);
        const float ws = std::max(std::fabs(f.left_speed_radps), std::fabs(f.right_speed_radps));
        m.peak_wheel_radps = std::max(m.peak_wheel_radps, ws);
    }
    m.settle_pitch_deg = std::fabs(static_cast<float>(sitl.plant().state().pitch_rad)) * kRadToDeg;
    return m;
}

void run_floor_study()
{
    PlantParams base;
    base.body_mass_kg = 0.300f;
    base.wheel_mass_kg = 0.046f;
    base.wheel_radius_m = 0.03275f;
    base.torque_constant_nm_per_a = 0.045f; // Stage 3A Ke order-of-magnitude proxy.
    base.motor_max_torque_nm = 0.050f;      // ~1.0A current limit cap.

    PlantParams nom = base;
    nom.com_height_m = 0.032f;
    const auto lqr_k = design_discrete_lqr(nom, 0.005f);

    std::printf("V4 Floor Robustness Study (392g, r=32.75mm, Kt=0.045, max_tq=50mN*m, +6deg "
                "release + 60ms*35mN*m push)\n");
    std::printf("Starter PID: torque_limit=0.045, max_tilt=0.45, max_pitch=0.20, max_i=0.08, "
                "pitch_kp=0.42, pitch_kd=0.038, speed_kp=0.14, speed_ki=0.04, yaw_kp=0.025\n");
    std::printf("Nominal LQR @ com=0.032m (torque_limit=0.050, max_tilt=0.45): "
                "[%.4f, %.4f, %.4f, %.4f]\n\n",
                static_cast<double>(lqr_k[0]), static_cast<double>(lqr_k[1]),
                static_cast<double>(lqr_k[2]), static_cast<double>(lqr_k[3]));

    const float coms[] = {0.022f, 0.032f, 0.042f};
    const float taus[] = {0.005f, 0.015f, 0.025f, 0.035f};

    auto print_row =
        [](const char *ctrl, float com_m, float tau_s, float off_rad, const StudyMetrics &m)
    {
        std::printf("  %-3s com=%.3f tau=%.3f off=%+.3f | %-4s %-5s | pkP=%5.2f° endP=%5.2f° "
                    "pkT=%5.1fmNm pkW=%5.1frad/s endV=%+.3fm/s\n",
                    ctrl, static_cast<double>(com_m), static_cast<double>(tau_s),
                    static_cast<double>(off_rad), m.survived ? "PASS" : "FAIL",
                    fault_name(m.final_fault), static_cast<double>(m.peak_pitch_deg),
                    static_cast<double>(m.settle_pitch_deg), static_cast<double>(m.peak_torque_mnm),
                    static_cast<double>(m.peak_wheel_radps), static_cast<double>(m.final_v_mps));
    };

    for (const float com_m : coms)
    {
        for (const float tau_s : taus)
        {
            PlantParams p = base;
            p.com_height_m = com_m;
            p.motor_tau_s = tau_s;
            print_row("PID", com_m, tau_s, 0.0f,
                      evaluate_case(StrategyKind::Pid, p, 0.045f, 0.45f, 0.0f, lqr_k, true));
            print_row("LQR", com_m, tau_s, 0.0f,
                      evaluate_case(StrategyKind::Lqr, p, 0.050f, 0.45f, 0.0f, lqr_k, true));
        }
    }

    std::printf("\nPitch-offset error check @ com=0.032m, tau=0.015s (±0.025 rad ≈ ±1.4°):\n");
    PlantParams off_p = base;
    off_p.com_height_m = 0.032f;
    off_p.motor_tau_s = 0.015f;
    for (const float off : {-0.025f, +0.025f})
    {
        print_row("PID", 0.032f, 0.015f, off,
                  evaluate_case(StrategyKind::Pid, off_p, 0.045f, 0.45f, off, lqr_k, false));
        print_row("LQR", 0.032f, 0.015f, off,
                  evaluate_case(StrategyKind::Lqr, off_p, 0.050f, 0.45f, off, lqr_k, false));
    }
}

bool write_json(const char *path, const std::vector<ScenarioRun> &runs,
                const std::array<float, 4> &lqr_k)
{
    std::FILE *fp = std::fopen(path, "w");
    if (!fp)
    {
        return false;
    }
    std::fprintf(fp, "{\n  \"lqr_k\": [%.5f, %.5f, %.5f, %.5f],\n  \"scenarios\": [\n",
                 static_cast<double>(lqr_k[0]), static_cast<double>(lqr_k[1]),
                 static_cast<double>(lqr_k[2]), static_cast<double>(lqr_k[3]));
    for (std::size_t s = 0; s < runs.size(); ++s)
    {
        const auto &run = runs[s];
        const TimeUs t0 = run.frames.empty() ? 0 : run.frames.front().time_us;
        std::fprintf(
            fp, "    {\n      \"id\": \"%s\",\n      \"title\": \"%s\",\n      \"frames\": [\n",
            run.id, run.title);
        bool first = true;
        // Downsample 200 Hz slow frames by 5 -> 40 Hz (25 ms) for compact smooth 3D playback.
        for (std::size_t i = 0; i < run.frames.size(); i += 5)
        {
            const auto &f = run.frames[i];
            if (!first)
            {
                std::fprintf(fp, ",\n");
            }
            first = false;
            const double t_s = static_cast<double>(f.time_us - t0) * 1e-6;
            // Compact array: [t, mode, fault, en, x, y, v, pitch, est_pitch, yaw, wl, wr, tl, tr,
            // ext]
            std::fprintf(
                fp,
                "        "
                "[%.3f,\"%s\",\"%s\",%u,%.4f,%.4f,%.4f,%.5f,%.5f,%.4f,%.3f,%.3f,%.4f,%.4f,%.3f]",
                t_s, mode_name(f.mode), fault_name(f.fault),
                static_cast<unsigned>(f.output_enabled), static_cast<double>(f.true_x_m),
                static_cast<double>(f.true_y_m), static_cast<double>(f.true_v_mps),
                static_cast<double>(f.true_pitch_rad), static_cast<double>(f.est_pitch_rad),
                static_cast<double>(f.true_yaw_rad), static_cast<double>(f.true_left_wheel_rad),
                static_cast<double>(f.true_right_wheel_rad), static_cast<double>(f.left_torque_nm),
                static_cast<double>(f.right_torque_nm), static_cast<double>(f.ext_pitch_torque_nm));
        }
        std::fprintf(fp, "\n      ]\n    }%s\n", s + 1 < runs.size() ? "," : "");
    }
    std::fprintf(fp, "  ]\n}\n");
    std::fclose(fp);
    return true;
}
} // namespace

int main(int argc, char **argv)
{
    if (argc == 2 && std::strcmp(argv[1], "--study") == 0)
    {
        run_floor_study();
        return 0;
    }

    const PlantParams params{};
    const auto lqr_k = design_discrete_lqr(params, 0.005f);
    const std::vector<ScenarioRun> runs = {run_pid_disturbance(), run_lqr_origin(),
                                           run_pid_drive_turn(), run_tilt_cutoff()};

    std::printf("DengFOC V4 C++ SITL (proxy 392g / r=32.75mm, 1kHz fast / 200Hz slow)\n");
    std::printf("Joseph-DARE LQR K @ 200Hz: [%.4f, %.4f, %.4f, %.4f]\n",
                static_cast<double>(lqr_k[0]), static_cast<double>(lqr_k[1]),
                static_cast<double>(lqr_k[2]), static_cast<double>(lqr_k[3]));
    for (const auto &run : runs)
    {
        if (run.frames.empty())
        {
            continue;
        }
        const auto &last = run.frames.back();
        std::printf("  %-18s -> final mode=%-9s fault=%-5s pitch=%+6.2f deg  pos=(%+.3f, %+.3f) m  "
                    "v=%+.3f m/s\n",
                    run.id, mode_name(last.mode), fault_name(last.fault),
                    static_cast<double>(last.true_pitch_rad) * (180.0 / 3.14159265358979323846),
                    static_cast<double>(last.true_x_m), static_cast<double>(last.true_y_m),
                    static_cast<double>(last.true_v_mps));
    }

    if (argc == 3 && std::strcmp(argv[1], "--json") == 0)
    {
        if (!write_json(argv[2], runs, lqr_k))
        {
            std::fprintf(stderr, "Failed to write JSON to %s\n", argv[2]);
            return 1;
        }
    }
    else if (argc == 3 && std::strcmp(argv[1], "--bin") == 0)
    {
        std::FILE *fp = std::fopen(argv[2], "wb");
        if (!fp)
        {
            std::fprintf(stderr, "Failed to open %s\n", argv[2]);
            return 1;
        }
        const auto &wire = runs[1].binary_wire;
        const bool ok = std::fwrite(wire.data(), 1, wire.size(), fp) == wire.size();
        std::fclose(fp);
        if (!ok)
        {
            return 1;
        }
        std::printf("Wrote %zu COBS binary telemetry bytes to %s\n", wire.size(), argv[2]);
    }
    return 0;
}
