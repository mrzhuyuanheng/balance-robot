#pragma once

#include "robot/foc_motor_adapter.hpp"
#include <memory>

namespace robot
{

struct V4FocAxisDiagnostics
{
    float offset_ia_v = 0.0f;
    float offset_ib_v = 0.0f;
    int align_result = -1; // -1=not run, 0=fail, 1..4=SimpleFOC driverAlign flag
    int pin_a = -1;
    int pin_b = -1;
    int pin_c = -1;
    float gain_a = 0.0f;
    float gain_b = 0.0f;
};

// ESP32 DengFOC V4 hardware stage backed by esp_simplefoc (BLDCDriver3PWM + InlineCurrentSense +
// BLDCMotor) and a zero-I2C CachedEncoderSensor fed by single-read 1kHz AS5600 samples.
// Note: Arduino/SimpleFOC headers are strictly isolated to v4_foc_stage.cpp.
class V4SimpleFocStage final : public FocHardwareStage
{
public:
    V4SimpleFocStage();
    ~V4SimpleFocStage() override;

    V4SimpleFocStage(const V4SimpleFocStage &) = delete;
    V4SimpleFocStage &operator=(const V4SimpleFocStage &) = delete;

    bool initialize_stage(const FocDriveConfig &config) override;
    void enable_axis(unsigned axis) override;
    void disable_axis(unsigned axis) override;
    void set_open_loop_electrical(unsigned axis, float uq_v, float ud_v,
                                  float electrical_angle_rad) override;
    bool complete_axis_calibration(unsigned axis, const FocAxisCalibration &calibration) override;
    FocCurrentSample run_closed_loop_iq(unsigned axis, float mechanical_angle_rad,
                                        float target_iq_a) override;

    V4FocAxisDiagnostics axis_diagnostics(unsigned axis) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace robot
