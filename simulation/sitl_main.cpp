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
