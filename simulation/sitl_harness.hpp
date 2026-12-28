#pragma once

#include "balance_plant.hpp"
#include "robot/complementary_filter.hpp"
#include "robot/loop_cadence.hpp"
#include "robot/lqr_controller.hpp"
#include "robot/pid_controller.hpp"
#include "robot/protocol.hpp"
#include "robot/runtime.hpp"
#include "robot/state_estimator.hpp"
#include "robot/telemetry_protocol.hpp"
#include <cstdint>
#include <string_view>
#include <vector>

namespace robot::sim
{

enum class StrategyKind
{
    Pid,
    Lqr
};

struct SitlFrame
{
    TimeUs time_us = 0;
    Mode mode = Mode::Boot;
    Fault fault = Fault::None;
    bool output_enabled = false;
    // Physical truth
    float true_x_m = 0;
    float true_y_m = 0;
    float true_v_mps = 0;
    float true_pitch_rad = 0;
    float true_pitch_rate_radps = 0;
    float true_yaw_rad = 0;
    float true_yaw_rate_radps = 0;
    float true_left_wheel_rad = 0;
    float true_right_wheel_rad = 0;
    // Onboard estimator & wheel tracker outputs
    bool state_valid = false;
    float est_x_m = 0;
    float est_v_mps = 0;
    float est_pitch_rad = 0;
    float est_pitch_rate_radps = 0;
    float m0_wrapped_rad = 0;
    float m1_wrapped_rad = 0;
    float left_speed_radps = 0;
    float right_speed_radps = 0;
    // Control & actuator outputs
    float cmd_speed_mps = 0;
    float cmd_yaw_rate_radps = 0;
    float left_torque_nm = 0;
    float right_torque_nm = 0;
    float left_iq_a = 0;
    float right_iq_a = 0;
    float ext_pitch_torque_nm = 0;
};

class SimMotors final : public MotorIO
{
public:
    explicit SimMotors(const BalancePlant &plant) : plant_(plant) {}

    CalibrationState calibration_state() const override
    {
        return calibration_;
    }

    bool start_calibration(std::uint32_t permit_generation) override;
    void disable() override;
    bool ready() const override;
    WheelFeedback feedback(TimeUs now) override;
    void write(MotorCommand command) override;
    void service(TimeUs now) override;

    MotorCommand command() const
    {
        return command_;
    }

private:
    const BalancePlant &plant_;
    CalibrationState calibration_ = CalibrationState::Idle;
    MotorCommand command_{};
    unsigned remaining_cal_ticks_ = 0;
};

// Runs the exact 1kHz/200Hz single-owner robot_core pipeline against BalancePlant.
class SitlHarness
{
public:
    explicit SitlHarness(StrategyKind strategy = StrategyKind::Pid, PlantParams params = {},
                         VirtualSensorConfig sensors = {});

    Result send_command(std::string_view line);
    void advance_ms(unsigned duration_ms, double external_pitch_torque_nm = 0,
                    bool record_slow_frames = true);

    BalancePlant &plant()
    {
        return plant_;
    }

    const BalancePlant &plant() const
    {
        return plant_;
    }

    Snapshot snapshot()
    {
        return runtime_.snapshot(now_us_);
    }

    bool imu_calibrated() const
    {
        return imu_conditioner_.calibrated();
    }

    const std::vector<SitlFrame> &frames() const
    {
        return frames_;
    }

    const std::vector<std::uint8_t> &binary_wire() const
    {
        return binary_wire_;
    }

    void clear_binary_wire()
    {
        binary_wire_.clear();
    }

    TimeUs now_us() const
    {
        return now_us_;
    }

private:
    BalancePlant plant_;
    PidController pid_{PidConfig{}};
    LqrController lqr_{LqrConfig{}};
    Runtime runtime_;
    SimMotors motors_;
    LoopCadence cadence_{5};
    ImuConditioner imu_conditioner_;
    ComplementaryFilter filter_{{0.4f, 0.05f}};
    WheelTracker wheels_;
    StateEstimator estimator_;
    MotorCommand latest_command_{};
    RobotState latest_state_{};
    EncoderSample latest_m0_{};
    EncoderSample latest_m1_{};
    TimeUs now_us_ = 1000;
    std::uint32_t sequence_ = 0;
    std::uint32_t permit_generation_ = 1;
    std::uint16_t boot_session_ = 0x5171u;
    std::uint16_t fast_seq_ = 0;
    std::uint16_t sys_seq_ = 0;
    std::uint16_t reply_seq_ = 0;
    unsigned binary_slow_ticks_ = 0;
    bool emergency_latched_ = false;
    std::vector<SitlFrame> frames_;
    std::vector<std::uint8_t> binary_wire_;
};

} // namespace robot::sim
