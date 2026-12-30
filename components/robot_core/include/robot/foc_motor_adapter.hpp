#pragma once

#include "robot/motors.hpp"
#include "robot/output_permit.hpp"
#include "robot/types.hpp"
#include <cstdint>

namespace robot
{

// All defaults are unconfigured/zero: never guess physical motor constants, voltages or limits.
struct FocDriveConfig
{
    bool configured = false;
    int pole_pairs[2] = {0, 0};
    int motor_sign[2] = {0, 0};            // +1 or -1 mapping forward wheel +N*m to axis +Iq.
    float torque_constant_nm_per_a = 0.0f; // Kt in N*m/A.
    float supply_voltage_v = 0.0f;
    float voltage_limit_v = 0.0f; // Must be > 0 and <= 0.5 * supply_voltage_v.
    float align_voltage_v = 0.0f; // Must be > 0 and <= voltage_limit_v.
    float current_limit_a = 0.0f;
    float current_pi_p_v_per_a = 0.0f;
    float current_pi_i_v_per_as = 0.0f;
    float current_lpf_tf_s = 0.002f;
    TimeUs gate_settle_us = 20000;
    TimeUs sweep_duration_us = 300000;
    TimeUs settle_duration_us = 80000;
    TimeUs zero_hold_us = 250000;
    TimeUs max_calibration_us = 3500000;
    TimeUs max_encoder_age_us = 5000;
    float min_calibration_move_rad = 0.08f;
    float max_pole_pair_error_rad = 0.65f;
    float min_bus_voltage_v = 0.0f; // 0 disables guard; >0 enforces bus >= min_bus_voltage_v.
};

bool valid_foc_config(const FocDriveConfig &config);

struct FocAxisCalibration
{
    int sensor_direction = 0; // +1 (CW) or -1 (CCW) matching SimpleFOC Direction.
    float zero_electric_angle_rad = 0.0f;
    bool valid = false;
};

struct FocCurrentSample
{
    float iq_a = 0.0f;
    float id_a = 0.0f;
    float uq_v = 0.0f;
    bool ok = false;
};

// Low-level dual-axis 3PWM + inline current-sense stage boundary (pure C++ SI types).
// Driven exclusively from CPU1 1kHz owner task; never opens its own I2C encoder bus.
class FocHardwareStage
{
public:
    virtual ~FocHardwareStage() = default;
    virtual bool initialize_stage(const FocDriveConfig &config) = 0;
    virtual void enable_axis(unsigned axis) = 0;
    virtual void disable_axis(unsigned axis) = 0;
    virtual void set_open_loop_electrical(unsigned axis, float uq_v, float ud_v,
                                          float electrical_angle_rad) = 0;
    virtual bool complete_axis_calibration(unsigned axis,
                                           const FocAxisCalibration &calibration) = 0;
    virtual FocCurrentSample run_closed_loop_iq(unsigned axis, float mechanical_angle_rad,
                                                float target_iq_a) = 0;
};

enum class FocCalibrationFailure : std::uint8_t
{
    None = 0,
    InvalidStart,
    PermitOrEncoder,
    Timeout,
    RotorNoMove,
    PolePairMismatch,
    StageAlignFailed,
    BusUnderVoltage
};

// Non-blocking 1kHz dual-axis FOC MotorIO coordinator.
// Enforces atomic board OutputPermit checks, single-axis-at-a-time abortable calibration,
// automatic power-down on return to Standby, N*m -> Iq conversion, and stale-encoder cutoff.
class FocMotorAdapter final : public MotorIO
{
public:
    FocMotorAdapter(OutputPermit &permit, FocHardwareStage &stage, FocDriveConfig config);

    bool initialize();

    CalibrationState calibration_state() const override
    {
        return calibration_state_;
    }

    bool start_calibration(std::uint32_t permit_generation) override;
    void disable() override;
    bool ready() const override;
    void set_encoders(const EncoderSample &m0, const EncoderSample &m1) override;
    void set_bus_voltage(float voltage_v, bool valid);
    WheelFeedback feedback(TimeUs now) override;
    void write(MotorCommand command) override;
    void service(TimeUs now) override;

    FocAxisCalibration axis_calibration(unsigned axis) const
    {
        return axis < 2 ? calibrated_[axis] : FocAxisCalibration{};
    }

    FocCalibrationFailure last_failure() const
    {
        return last_failure_;
    }

    unsigned last_failure_axis() const
    {
        return last_failure_axis_;
    }

    float last_moved_rad() const
    {
        return last_moved_rad_;
    }

private:
    enum class CalStep
    {
        None,
        GateSettle,
        AxisStart,
        SweepForward,
        SweepBackward,
        SweepSettle,
        ZeroHold
    };

    void abort_to(CalibrationState next_state);
    bool bus_voltage_ok() const;
    bool encoders_fresh(TimeUs now) const;
    void update_unwrapped_calibration_angle(unsigned axis, float raw_angle_rad);

    OutputPermit &permit_;
    FocHardwareStage &stage_;
    FocDriveConfig config_;
    CalibrationState calibration_state_ = CalibrationState::Unavailable;
    EncoderSample encoders_[2]{};
    float bus_voltage_v_ = 0.0f;
    bool bus_voltage_valid_ = false;
    FocAxisCalibration calibrated_[2]{};
    FocCurrentSample latest_current_[2]{};
    TimeUs latest_current_us_ = 0;
    MotorCommand command_{};
    std::uint32_t active_generation_ = 0;
    bool active_output_ = false;

    // Non-blocking calibration state machine fields
    CalStep cal_step_ = CalStep::None;
    unsigned cal_axis_ = 0;
    TimeUs cal_started_us_ = 0;
    TimeUs step_started_us_ = 0;
    bool cal_time_seeded_ = false;
    bool unwrap_seeded_ = false;
    float prev_raw_angle_rad_ = 0.0f;
    float unwrapped_angle_rad_ = 0.0f;
    float mid_unwrapped_rad_ = 0.0f;
    int detected_direction_ = 0;
    FocCalibrationFailure last_failure_ = FocCalibrationFailure::None;
    unsigned last_failure_axis_ = 0;
    float last_moved_rad_ = 0.0f;
};

} // namespace robot
