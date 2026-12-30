#include "sitl_harness.hpp"
#include "test_support.hpp"
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace robot;
using namespace robot::sim;

namespace
{
void bringup_stationary_and_calibrate(SitlHarness &sitl)
{
    // 1. Hold robot still on stand: explicitly calibrate motors and collect 150 IMU stationary
    // samples (750 ms @ 200 Hz) to learn 3-axis gyro bias under non-identity chip mounting.
    CHECK(sitl.send_command("calibrate").code == ResultCode::Applied);
    sitl.advance_ms(850, 0, false);
    CHECK(sitl.imu_calibrated());
    CHECK(sitl.snapshot().mode == Mode::Standby);
}

void tune_pid(SitlHarness &sitl)
{
    for (const char *cmd : {"set torque_limit 0.12", "set max_tilt 0.65", "set max_pitch 0.25",
                            "set max_i_pitch 0.10", "set pitch_kp 0.48", "set pitch_kd 0.042",
                            "set speed_kp 0.18", "set speed_ki 0.05", "set yaw_kp 0.030"})
    {
        CHECK(sitl.send_command(cmd).code == ResultCode::Applied);
    }
}
} // namespace

void uncontrolled_fall()
{
    SitlHarness sitl(StrategyKind::Pid);
    sitl.plant().release_hold(0.0872665); // +5 deg forward lean, motors unarmed.
    sitl.advance_ms(450);
    const auto &s = sitl.plant().state();
    // Gravity topples the body forward to the ground stop and kicks unlocked wheels slightly back.
    CHECK(s.pitch_rad > 0.8);
    CHECK(s.x_m < -0.002);
    CHECK(near(static_cast<float>(s.applied_left_nm), 0));
    CHECK(near(static_cast<float>(s.applied_right_nm), 0));
}

void pid_recovery_and_disturbance()
{
    SitlHarness sitl(StrategyKind::Pid);
    // Rest against kickstand at +6 deg (0.10472 rad) during stationary startup calibration.
    sitl.plant().reset(0.10472, true);
    bringup_stationary_and_calibrate(sitl);
    tune_pid(sitl);

    // Release kickstand and arm balance control.
    sitl.plant().release_hold();
    CHECK(sitl.send_command("arm").code == ResultCode::Applied);
    sitl.advance_ms(2200);
    CHECK(sitl.snapshot().mode == Mode::Balancing);
    CHECK(std::fabs(sitl.plant().state().pitch_rad) < 0.02);
    CHECK(std::fabs(sitl.plant().state().v_mps) < 0.05);

    // Inject a 60ms forward external torque impulse (+0.050 N*m) and verify transient + recovery.
    sitl.advance_ms(60, 0.050);
    CHECK(std::fabs(sitl.plant().state().pitch_rad) > 0.015 ||
          std::fabs(sitl.plant().state().v_mps) > 0.04);
    sitl.advance_ms(7500);
    CHECK(sitl.snapshot().mode == Mode::Balancing);
    CHECK(std::fabs(sitl.plant().state().pitch_rad) < 0.015);
    CHECK(std::fabs(sitl.plant().state().v_mps) < 0.025);
}

void lqr_return_to_origin()
{
    SitlHarness sitl(StrategyKind::Lqr);
    sitl.plant().reset(0.10472, true);
    bringup_stationary_and_calibrate(sitl);

    const auto k = design_discrete_lqr(sitl.plant().params(), 0.005f);
    // All 4 gains must be negative because positive forward torque produces negative pitch accel.
    CHECK(k[0] < -0.01f && k[1] < 0 && k[2] < 0 && k[3] < 0);

    char cmd[64];
    CHECK(sitl.send_command("set torque_limit 0.12").code == ResultCode::Applied);
    CHECK(sitl.send_command("set max_tilt 0.65").code == ResultCode::Applied);
    CHECK(sitl.send_command("set yaw_kp 0.025").code == ResultCode::Applied);
    for (unsigned i = 0; i < 4; ++i)
    {
        std::snprintf(cmd, sizeof(cmd), "set lqr_k%u %.6f", i, static_cast<double>(k[i]));
        CHECK(sitl.send_command(cmd).code == ResultCode::Applied);
    }

    // Release from +6 deg kickstand: LQR must both upright the body AND return position near 0m!
    sitl.plant().release_hold();
    CHECK(sitl.send_command("arm").code == ResultCode::Applied);
    sitl.advance_ms(3200);
    CHECK(sitl.snapshot().mode == Mode::Balancing);
    CHECK(std::fabs(sitl.plant().state().pitch_rad) < 0.015);
    CHECK(std::fabs(sitl.plant().state().x_m) < 0.025);
    CHECK(std::fabs(sitl.plant().state().v_mps) < 0.03);
}

void drive_and_yaw()
{
    SitlHarness sitl(StrategyKind::Pid);
    bringup_stationary_and_calibrate(sitl);
    tune_pid(sitl);
    sitl.plant().release_hold(0.0);
    sitl.advance_ms(10);
    CHECK(sitl.send_command("arm").code == ResultCode::Applied);
    CHECK(sitl.send_command("acquire").code == ResultCode::Applied);

    // Command +0.20 m/s forward travel and +0.50 rad/s left turn for 2.0 seconds, renewing lease.
    for (unsigned step = 0; step < 4; ++step)
    {
        CHECK(sitl.send_command("drive 0.20 0.50").code == ResultCode::Applied);
        sitl.advance_ms(500);
    }
    CHECK(sitl.snapshot().mode == Mode::Balancing);
    CHECK(sitl.plant().state().x_m > 0.20);
    CHECK(sitl.plant().state().yaw_rad > 0.50);

    // Stop command clears target and decelerates cleanly back to hover without falling.
    CHECK(sitl.send_command("stop").code == ResultCode::Applied);
    sitl.advance_ms(3200);
    CHECK(sitl.snapshot().mode == Mode::Balancing);
    CHECK(std::fabs(sitl.plant().state().v_mps) < 0.05);
    CHECK(std::fabs(sitl.plant().state().yaw_rate_radps) < 0.08);
    CHECK(std::fabs(sitl.plant().state().pitch_rad) < 0.02);
}

void tilt_cutoff()
{
    SitlHarness sitl(StrategyKind::Pid);
    bringup_stationary_and_calibrate(sitl);
    tune_pid(sitl);
    sitl.plant().release_hold();
    CHECK(sitl.send_command("arm").code == ResultCode::Applied);

    // External push exceeding dual-motor righting authority (0.45 N*m) knocks vehicle past
    // max_tilt (0.65 rad ~ 37.2 deg): Runtime must latch Fault::Tilt and kill motor torque.
    sitl.advance_ms(350, 0.45);
    CHECK(sitl.snapshot().mode == Mode::Fault);
    CHECK(sitl.snapshot().fault == Fault::Tilt);
    sitl.advance_ms(50);
    CHECK(std::fabs(sitl.plant().state().applied_left_nm) < 1e-4);
    CHECK(std::fabs(sitl.plant().state().applied_right_nm) < 1e-4);
}

void floor_robustness_envelope()
{
    PlantParams base;
    base.body_mass_kg = 0.300f;
    base.wheel_mass_kg = 0.046f;
    base.wheel_radius_m = 0.03275f;
    base.torque_constant_nm_per_a = 0.045f;
    base.motor_max_torque_nm = 0.050f;

    PlantParams nom = base;
    nom.com_height_m = 0.032f;
    const auto lqr_k = design_discrete_lqr(nom, 0.005f);

    for (const float com_m : {0.022f, 0.032f, 0.042f})
    {
        for (const float tau_s : {0.005f, 0.015f, 0.025f})
        {
            PlantParams p = base;
            p.com_height_m = com_m;
            p.motor_tau_s = tau_s;

            // Starter PID
            {
                SitlHarness sitl(StrategyKind::Pid, p);
                sitl.plant().reset(0.10472, true);
                bringup_stationary_and_calibrate(sitl);
                for (const char *cmd :
                     {"set torque_limit 0.050", "set max_tilt 0.45", "set max_pitch 0.20",
                      "set max_i_pitch 0.08", "set pitch_kp 0.42", "set pitch_kd 0.038",
                      "set speed_kp 0.14", "set speed_ki 0.04", "set yaw_kp 0.025"})
                {
                    CHECK(sitl.send_command(cmd).code == ResultCode::Applied);
                }
                sitl.plant().release_hold();
                CHECK(sitl.send_command("arm").code == ResultCode::Applied);
                sitl.advance_ms(2000);
                sitl.advance_ms(60, 0.035);
                sitl.advance_ms(3940);
                CHECK(sitl.snapshot().mode == Mode::Balancing);
                CHECK(sitl.snapshot().fault == Fault::None);
                CHECK(std::fabs(sitl.plant().state().pitch_rad) < 0.04);
            }

            // Nominal LQR evaluated across mismatched COM height and motor lag.
            {
                SitlHarness sitl(StrategyKind::Lqr, p);
                sitl.plant().reset(0.10472, true);
                bringup_stationary_and_calibrate(sitl);
                CHECK(sitl.send_command("set torque_limit 0.050").code == ResultCode::Applied);
                CHECK(sitl.send_command("set max_tilt 0.45").code == ResultCode::Applied);
                CHECK(sitl.send_command("set yaw_kp 0.025").code == ResultCode::Applied);
                char cmd[64];
                for (unsigned i = 0; i < 4; ++i)
                {
                    std::snprintf(cmd, sizeof(cmd), "set lqr_k%u %.6f", i,
                                  static_cast<double>(lqr_k[i]));
                    CHECK(sitl.send_command(cmd).code == ResultCode::Applied);
                }
                sitl.plant().release_hold();
                CHECK(sitl.send_command("arm").code == ResultCode::Applied);
                sitl.advance_ms(2000);
                sitl.advance_ms(60, 0.035);
                sitl.advance_ms(3940);
                CHECK(sitl.snapshot().mode == Mode::Balancing);
                CHECK(sitl.snapshot().fault == Fault::None);
                CHECK(std::fabs(sitl.plant().state().pitch_rad) < 0.04);
            }
        }
    }
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);

    const struct
    {
        const char *name;
        void (*run)();
    } cases[] = {{"uncontrolled_fall", uncontrolled_fall},
                 {"pid_recovery_and_disturbance", pid_recovery_and_disturbance},
                 {"lqr_return_to_origin", lqr_return_to_origin},
                 {"drive_and_yaw", drive_and_yaw},
                 {"tilt_cutoff", tilt_cutoff},
                 {"floor_robustness_envelope", floor_robustness_envelope}};

    for (const auto &test : cases)
    {
        if (std::strcmp(argv[1], test.name) == 0)
        {
            test.run();
            std::puts("PASS");
            return 0;
        }
    }
    return 2;
}
