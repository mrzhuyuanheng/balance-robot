#include "robot/v4_foc_stage.hpp"
#include "bsp/esp-bsp.h"
#include "esp_simplefoc.h"

#include <cmath>
#include <new>
#include <optional>

namespace robot
{
namespace
{

// Feeds single-read CPU1 AS5600 angles into BLDCMotor without opening a second i2c_bus handle
// or issuing duplicate I2C register transactions inside loopFOC().
class CachedEncoderSensor final : public Sensor
{
public:
    void initialize()
    {
        Sensor::init();
    }

    void set_cached_angle(float angle_rad)
    {
        cached_angle_rad_ = angle_rad;
    }

    float getSensorAngle() override
    {
        return cached_angle_rad_;
    }

private:
    float cached_angle_rad_ = 0.0f;
};

struct AxisObjects
{
    CachedEncoderSensor sensor;
    std::optional<BLDCDriver3PWM> driver;
    std::optional<InlineCurrentSense> current;
    std::optional<BLDCMotor> motor;
    V4FocAxisDiagnostics diag{};
    int default_pin_a = -1;
    int default_pin_b = -1;
    float default_gain = 0.0f;
    bool ready = false;
};

} // namespace

struct V4SimpleFocStage::Impl
{
    AxisObjects axes[BSP_MOTOR_AXIS_COUNT];
};

V4SimpleFocStage::V4SimpleFocStage() = default;
V4SimpleFocStage::~V4SimpleFocStage() = default;

bool V4SimpleFocStage::initialize_stage(const FocDriveConfig &config)
{
    // Silence SimpleFOC debug output so it never writes raw text to UART0.
    SimpleFOCDebug::enable(nullptr);

    if (!valid_foc_config(config))
    {
        return false;
    }

    const auto *board_ptr = bsp_board_get_config();
    if (board_ptr == nullptr || !std::isfinite(board_ptr->shunt_ohms) ||
        board_ptr->shunt_ohms <= 0.0f || !std::isfinite(board_ptr->current_gain) ||
        board_ptr->current_gain <= 0.0f)
    {
        return false;
    }
    const auto &board = *board_ptr;

    impl_.reset(new (std::nothrow) Impl());
    if (!impl_)
    {
        return false;
    }

    for (unsigned axis_idx = 0; axis_idx < BSP_MOTOR_AXIS_COUNT; ++axis_idx)
    {
        auto &ax = impl_->axes[axis_idx];
        const auto &pins = board.axes[axis_idx];

        ax.sensor.min_elapsed_time = 0.010f;
        ax.sensor.initialize();

        ax.driver.emplace(pins.pwm[0], pins.pwm[1], pins.pwm[2]);
        ax.driver->voltage_power_supply = config.supply_voltage_v;
        ax.driver->voltage_limit = config.supply_voltage_v;
        if (!ax.driver->init(static_cast<int>(axis_idx)))
        {
            return false;
        }
        ax.driver->setPwm(0.0f, 0.0f, 0.0f);
        ax.driver->disable();

        ax.current.emplace(board.shunt_ohms, board.current_gain, pins.current_adc[0],
                           pins.current_adc[1]);
        ax.current->linkDriver(&*ax.driver);
        if (!ax.current->init())
        {
            return false;
        }
        // Save measured zero-current ADC offsets before range validation so USB-only diagnostics
        // still expose out-of-range voltages if the INA240 supply rail is unpowered.
        ax.default_pin_a = pins.current_adc[0];
        ax.default_pin_b = pins.current_adc[1];
        ax.default_gain = 1.0f / (board.shunt_ohms * board.current_gain);
        ax.diag.offset_ia_v = ax.current->offset_ia;
        ax.diag.offset_ib_v = ax.current->offset_ib;
        ax.diag.pin_a = ax.current->pinA;
        ax.diag.pin_b = ax.current->pinB;
        ax.diag.pin_c = ax.current->pinC;
        ax.diag.gain_a = ax.current->gain_a;
        ax.diag.gain_b = ax.current->gain_b;
        if (!std::isfinite(ax.current->offset_ia) || !std::isfinite(ax.current->offset_ib) ||
            ax.current->offset_ia < 0.3f || ax.current->offset_ia > 3.0f ||
            ax.current->offset_ib < 0.3f || ax.current->offset_ib > 3.0f)
        {
            return false;
        }

        ax.motor.emplace(config.pole_pairs[axis_idx]);
        auto &motor = *ax.motor;
        motor.linkDriver(&*ax.driver);
        motor.linkSensor(&ax.sensor);
        motor.linkCurrentSense(&*ax.current);
        motor.controller = MotionControlType::torque;
        motor.torque_controller = TorqueControlType::foc_current;
        motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
        motor.voltage_limit = config.voltage_limit_v;
        motor.voltage_sensor_align = config.align_voltage_v;
        motor.current_limit = config.current_limit_a;
        motor.PID_current_q.P = motor.PID_current_d.P = config.current_pi_p_v_per_a;
        motor.PID_current_q.I = motor.PID_current_d.I = config.current_pi_i_v_per_as;
        motor.PID_current_q.D = motor.PID_current_d.D = 0.0f;
        motor.LPF_current_q.Tf = motor.LPF_current_d.Tf = config.current_lpf_tf_s;
        motor.updateCurrentLimit(config.current_limit_a);
        motor.updateVoltageLimit(config.voltage_limit_v);
        if (!motor.init())
        {
            motor.disable();
            return false;
        }
        motor.disable();
        ax.ready = false;
    }

    return true;
}

void V4SimpleFocStage::enable_axis(unsigned axis)
{
    if (!impl_ || axis >= BSP_MOTOR_AXIS_COUNT || !impl_->axes[axis].motor)
    {
        return;
    }
    impl_->axes[axis].motor->enable();
}

void V4SimpleFocStage::disable_axis(unsigned axis)
{
    if (!impl_ || axis >= BSP_MOTOR_AXIS_COUNT || !impl_->axes[axis].motor)
    {
        return;
    }
    impl_->axes[axis].motor->disable();
}

void V4SimpleFocStage::set_open_loop_electrical(unsigned axis, float uq_v, float ud_v,
                                                float electrical_angle_rad)
{
    if (!impl_ || axis >= BSP_MOTOR_AXIS_COUNT || !impl_->axes[axis].motor)
    {
        return;
    }
    impl_->axes[axis].motor->setPhaseVoltage(uq_v, ud_v, electrical_angle_rad);
}

bool V4SimpleFocStage::complete_axis_calibration(unsigned axis,
                                                 const FocAxisCalibration &calibration)
{
    if (!impl_ || axis >= BSP_MOTOR_AXIS_COUNT || !calibration.valid || !impl_->axes[axis].motor)
    {
        return false;
    }
    auto &ax = impl_->axes[axis];
    auto &motor = *ax.motor;
    if (!ax.current || !ax.driver)
    {
        motor.disable();
        ax.ready = false;
        return false;
    }
    // Restore clean BSP defaults so a prior failed driverAlign() cannot poison a retry.
    ax.current->pinA = ax.default_pin_a;
    ax.current->pinB = ax.default_pin_b;
    ax.current->pinC = NOT_SET;
    ax.current->gain_a = ax.default_gain;
    ax.current->gain_b = ax.default_gain;
    ax.current->gain_c = ax.default_gain;

    // Re-measure zero-current ADC offsets live under 12V and GPIO12=HIGH with zero-differential
    // centered PWM so boot-time 5V-USB offsets do not bias driverAlign().
    const float zero_v = motor.modulation_centered ? (ax.driver->voltage_limit * 0.5f) : 0.0f;
    ax.driver->setPwm(zero_v, zero_v, zero_v);
    _delay(20);
    constexpr int live_offset_samples = 200;
    float sum_a = 0.0f;
    float sum_b = 0.0f;
    for (int i = 0; i < live_offset_samples; ++i)
    {
        sum_a += _readADCVoltageInline(ax.current->pinA, ax.current->params);
        sum_b += _readADCVoltageInline(ax.current->pinB, ax.current->params);
        _delay(1);
    }
    ax.current->offset_ia = sum_a / static_cast<float>(live_offset_samples);
    ax.current->offset_ib = sum_b / static_cast<float>(live_offset_samples);
    ax.current->offset_ic = 0.0f;
    ax.diag.offset_ia_v = ax.current->offset_ia;
    ax.diag.offset_ib_v = ax.current->offset_ib;
    if (!std::isfinite(ax.current->offset_ia) || !std::isfinite(ax.current->offset_ib) ||
        ax.current->offset_ia < 0.3f || ax.current->offset_ia > 3.0f ||
        ax.current->offset_ib < 0.3f || ax.current->offset_ib > 3.0f)
    {
        ax.driver->setPwm(0.0f, 0.0f, 0.0f);
        motor.disable();
        ax.ready = false;
        return false;
    }

    ax.current->skip_align = false;
    const int align_res =
        ax.current->driverAlign(motor.voltage_sensor_align, motor.modulation_centered);
    ax.driver->setPwm(0.0f, 0.0f, 0.0f);
    ax.diag.align_result = align_res;
    ax.diag.pin_a = ax.current->pinA;
    ax.diag.pin_b = ax.current->pinB;
    ax.diag.pin_c = ax.current->pinC;
    ax.diag.gain_a = ax.current->gain_a;
    ax.diag.gain_b = ax.current->gain_b;
    if (align_res <= 0)
    {
        motor.disable();
        ax.ready = false;
        return false;
    }
    // Current sense is already aligned above; skip duplicate driverAlign() inside initFOC().
    ax.current->skip_align = true;
    motor.sensor_direction = (calibration.sensor_direction >= 0) ? Direction::CW : Direction::CCW;
    motor.zero_electric_angle = calibration.zero_electric_angle_rad;
    if (!motor.initFOC())
    {
        motor.disable();
        ax.ready = false;
        return false;
    }
    ax.ready = true;
    return true;
}

V4FocAxisDiagnostics V4SimpleFocStage::axis_diagnostics(unsigned axis) const
{
    if (!impl_ || axis >= BSP_MOTOR_AXIS_COUNT)
    {
        return {};
    }
    return impl_->axes[axis].diag;
}

FocCurrentSample V4SimpleFocStage::run_closed_loop_iq(unsigned axis, float mechanical_angle_rad,
                                                      float target_iq_a)
{
    if (!impl_ || axis >= BSP_MOTOR_AXIS_COUNT)
    {
        return {};
    }
    auto &ax = impl_->axes[axis];
    if (!ax.ready || !ax.motor)
    {
        return {};
    }
    ax.sensor.set_cached_angle(mechanical_angle_rad);
    auto &motor = *ax.motor;
    // In Arduino-FOC 2.4 torque mode, move() sets current_sp and loopFOC() immediately samples
    // ADC currents, runs the d/q PI controllers and updates PWM without a 1-tick delay.
    motor.move(target_iq_a);
    motor.loopFOC();
    return {motor.current.q, motor.current.d, motor.voltage.q,
            std::isfinite(motor.current.q) && std::isfinite(motor.voltage.q)};
}

} // namespace robot
