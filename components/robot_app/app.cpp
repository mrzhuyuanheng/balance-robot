#include "robot/idf_app.hpp"
#include "robot/idf_channels.hpp"
#include "robot/loop_cadence.hpp"
#include "robot/runtime.hpp"
#include "robot/complementary_filter.hpp"
#include "robot/imu_conditioner.hpp"
#include "robot/state_estimator.hpp"
#include "robot/wheel_tracker.hpp"
#include "robot/pid_controller.hpp"
#include "robot/lqr_controller.hpp"
#include "robot/motors.hpp"
#include "robot/bmi160.hpp"
#include "robot/as5600.hpp"
#include "robot/i2c_register_io.hpp"
#include "robot/uart_transport.hpp"
#include "robot/v4_bus_voltage.hpp"
#include "robot/v4_output_permit.hpp"
#if CONFIG_ROBOT_V4_BENCH_FOC
#include "robot/foc_motor_adapter.hpp"
#include "robot/v4_foc_stage.hpp"
#endif
#include "sdkconfig.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/task.h"
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <type_traits>

namespace robot
{
namespace
{
constexpr unsigned fast_period_ms =
    2; // 2ms fast slice covering dual-AS5600 + dual-FOC (~1.1ms active).
constexpr unsigned slow_slice_ms =
    3; // 3ms slow slice covering dual-AS5600 + dual-FOC + BMI160 (~2.4ms active).
constexpr unsigned slow_divider =
    2; // 2 encoder/FOC slices per 5ms (400Hz avg / exact 200Hz outer).
constexpr unsigned encoder_status_interval = 8; // 50Hz per-axis AS5600 magnet check.
constexpr unsigned m0_status_phase = 0;         // Checks on 3ms slow slices 2, 10, 18...
constexpr unsigned m1_status_phase = 4;         // Checks on 3ms slow slices 6, 14, 22...
constexpr unsigned request_capacity = 4;
constexpr unsigned reply_capacity = 8;
constexpr unsigned fast_telemetry_capacity = 4;
constexpr unsigned binary_fast_divider = 4;    // 200Hz / 4 = 50Hz FastState (4,400 B/s).
constexpr unsigned binary_system_divider = 40; // 200Hz / 40 = 5Hz SystemHealth (240 B/s).
#if CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS
constexpr TelemetryMode default_telemetry_mode = TelemetryMode::Text;
#else
constexpr TelemetryMode default_telemetry_mode = TelemetryMode::Off;
#endif
#if CONFIG_ROBOT_V4_BENCH_FOC
// max_tick_dt_s allows Mode::Calibrating to run, while max_tilt_rad=0,
// wheel_torque_limit_nm=0 and unconfigured controller keep arm locked out (not_ready).
constexpr RuntimeConfig bench_foc_runtime_config{{5000000, 0, 0},       25000, 0.05f, 0, 0,
                                                 default_telemetry_mode};

FocDriveConfig bench_foc_drive_config()
{
    FocDriveConfig c;
    c.configured = true;
    c.pole_pairs[0] = 7;
    c.pole_pairs[1] = 7;
    // Verified physical wheel forward signs with logo facing rear (-X).
    c.motor_sign[0] = -1;
    c.motor_sign[1] = 1;
    // Calibration-only placeholder; unused because arm remains rejected (not_ready).
    c.torque_constant_nm_per_a = 0.05f;
    c.supply_voltage_v = 12.0f;
    c.voltage_limit_v = 6.0f; // Half-bus ceiling; align remains gentle 3.0V.
    c.align_voltage_v = 3.0f;
    c.current_limit_a = 1.0f; // Torque still clamped by RAM set torque_limit (boot default 0).
    c.current_pi_p_v_per_a = 2.0f;
    c.current_pi_i_v_per_as = 350.0f;
    c.current_lpf_tf_s = 0.002f;
    c.gate_settle_us = 20000;
    c.sweep_duration_us = 500000;
    c.settle_duration_us = 150000;
    c.zero_hold_us = 500000;
    c.max_calibration_us = 20000000;
    c.max_encoder_age_us = 10000;
    c.min_calibration_move_rad = 0.08f;
    c.max_pole_pair_error_rad = 0.75f;
    c.min_bus_voltage_v = 9.5f; // 3S LiPo (~3.17V/cell) guard & USB-only anti-enable lockout.
    return c;
}

const char *calibration_state_name(CalibrationState state)
{
    switch (state)
    {
    case CalibrationState::Unavailable:
        return "unavailable";
    case CalibrationState::Idle:
        return "idle";
    case CalibrationState::Running:
        return "running";
    case CalibrationState::Ready:
        return "ready";
    case CalibrationState::Failed:
        return "failed";
    }
    return "unknown";
}

#else
constexpr RuntimeConfig diagnostic_runtime_config{{5000000, 0, 0},       0, 0, 0, 0,
                                                  default_telemetry_mode};
#endif
constexpr ComplementaryConfig diagnostic_filter_config{0.5f, 0.1f};
// Stationary bias collection criteria (200 samples @ 200Hz = 1s).
constexpr ImuBiasConfig default_imu_bias_config{200, 0.15f, 8.5f, 11.0f, 0.08f};
// Verified on physical DengFOC V4 chassis with logo facing rear (-X):
// BMI160 is rotated 180 deg around +Z (det = +1); M0 is left (-1), M1 is right (+1).
constexpr ImuMountConfig v4_imu_mount{true, {0, 1, 2}, {-1, -1, 1}};
constexpr WheelMountConfig v4_wheel_mount{true, 0, 1, -1, 1, 25000, 5000};
// Nominal 65.5mm wheel outer diameter from vehicle spec (170x65.5x88mm, 392g, 12V).
constexpr GeometryConfig v4_geometry{true, 0.03275f};
// Diagnostic 1kHz encoder tracking parameters, not physical vehicle tuning constants.
constexpr AxisTrackerConfig diagnostic_axis_config{0.015f, 0.05f, 2.0f};
constexpr TimeUs display_max_age_us = 100000; // Display only, not vehicle safety.
ConsoleChannels channels;
V4OutputPermit board_permit;
EmergencyStop emergency_stop(V4OutputPermit::revoke_callback, &board_permit);
UartTransport uart;

#if CONFIG_ROBOT_V4_BENCH_FOC
void post_app_notice(const char *text)
{
    TextFrame frame;
    std::snprintf(frame.text, sizeof(frame.text), "%s", text);
    xQueueSend(channels.text, &frame, 0);
}
#endif

std::uint16_t age_u16(TimeUs now, TimeUs sample_us)
{
    if (sample_us == 0 || now < sample_us)
    {
        return 0xFFFFu;
    }
    const TimeUs age = now - sample_us;
    return age > 0xFFFFu ? 0xFFFFu : static_cast<std::uint16_t>(age);
}

std::uint16_t sat_u16(std::uint32_t value)
{
    return value > 0xFFFFu ? 0xFFFFu : static_cast<std::uint16_t>(value);
}

int discard_sdk_log(const char *, va_list)
{
    return 0;
}

TimeUs now_us()
{
    return static_cast<TimeUs>(esp_timer_get_time());
}

// A single concrete application: no factories, sensor registry or simulation
// branch. Driver/filter samples are diagnostic native axes, NOT vehicle states.
class Application
{
public:
    Application()
#if CONFIG_ROBOT_V4_BENCH_FOC
        : runtime_(controller_, bench_foc_runtime_config),
          motors_(board_permit, foc_stage_, bench_foc_drive_config()),
#else
        : runtime_(controller_, diagnostic_runtime_config),
#endif
          bmi160_(imu_io_), m0_(m0_io_, encoder_status_interval, m0_status_phase),
          m1_(m1_io_, encoder_status_interval, m1_status_phase),
          imu_conditioner_(v4_imu_mount, default_imu_bias_config),
          diagnostic_filter_(diagnostic_filter_config), vehicle_filter_(diagnostic_filter_config),
          wheels_(diagnostic_axis_config, v4_wheel_mount), estimator_(v4_geometry)
    {
    }

    void initialize()
    {
        const bool buses = board_.initialize_buses() == ESP_OK;
        // Attempt each endpoint independently so one broken device cannot hide others.
        const bool imu_endpoint = imu_io_.initialize(board_, 0, 0x69);
        const bool m0_endpoint = m0_io_.initialize(board_, 0, 0x36);
        const bool m1_endpoint = m1_io_.initialize(board_, 1, 0x36);
        diagnostics_.buses_initialized = buses;
        bool imu_ready = false;
        if (imu_endpoint)
        {
            for (unsigned attempt = 0; attempt < 3 && !imu_ready; ++attempt)
            {
                if (attempt > 0)
                {
                    vTaskDelay(pdMS_TO_TICKS(20));
                }
                imu_ready = bmi160_.initialize();
            }
        }
        diagnostics_.imu_endpoint_initialized = imu_ready;
        diagnostics_.m0_endpoint_initialized = m0_endpoint;
        diagnostics_.m1_endpoint_initialized = m1_endpoint;
        bus_voltage_.initialize();
        sample_bus_voltage();
#if CONFIG_ROBOT_V4_BENCH_FOC
        // Initialize PWM/ADC offsets while GPIO12 stays LOW.
        const bool foc_ok = motors_.initialize();
        last_cal_state_ = motors_.calibration_state();
        const auto d0 = foc_stage_.axis_diagnostics(0);
        const auto d1 = foc_stage_.axis_diagnostics(1);
        char msg[128];
        std::snprintf(msg, sizeof(msg), "foc_init ok=%d cal=%s m0_off=%.3f,%.3f m1_off=%.3f,%.3f\n",
                      foc_ok ? 1 : 0, calibration_state_name(last_cal_state_), d0.offset_ia_v,
                      d0.offset_ib_v, d1.offset_ia_v, d1.offset_ib_v);
        post_app_notice(msg);
#endif
        // Enter Standby only after sensors (and optional bench FOC init) complete.
        runtime_.start();
    }

    void service_fast(TimeUs now, bool emergency_latched)
    {
        if (emergency_latched)
        {
            motors_.disable();
            runtime_.emergency(now);
        }
        // Single-source 400Hz (2ms/3ms) encoder acquisition feeds diagnostics, wheel tracking and
        // MotorIO.
        const auto m0 = m0_.read();
        const auto m1 = m1_.read();
        const auto tracked0 = wheels_.update_axis(0, m0);
        const auto tracked1 = wheels_.update_axis(1, m1);
        diagnostics_.encoders[0] = {m0.angle_rad, tracked0.speed_radps, m0.magnet_status,
                                    m0_.health()};
        diagnostics_.encoders[1] = {m1.angle_rad, tracked1.speed_radps, m1.magnet_status,
                                    m1_.health()};
        motors_.set_encoders(m0, m1);
        motors_.service(now_us());
    }

    void tick_slow(float dt_s, std::uint32_t permit_generation, bool emergency_latched)
    {
        // BMI160 shares I2C0 with M0 AS5600 and runs serially on this same CPU1 task.
        diagnostics_.imu = bmi160_.read();
        diagnostics_.imu_initialized = bmi160_.initialized();
        diagnostics_.imu_health = bmi160_.health();
        // Sample evaluation time AFTER all I2C reads so captured_us <= eval_now holds strictly.
        const TimeUs eval_now = now_us();
        auto filter_sample = diagnostics_.imu;
        filter_sample.valid = diagnostics_.imu_health.valid(eval_now, display_max_age_us);
        diagnostics_.attitude = diagnostic_filter_.update(filter_sample);
        // ImuMountConfig, WheelMountConfig and GeometryConfig (nominal 65.5mm diameter)
        // are enabled for live RobotState estimation; NullMotors and unconfigured
        // PID/LQR gains and safety limits keep arm disabled.
        const auto body_imu = imu_conditioner_.update(filter_sample);
        const auto body_attitude =
            apply_pitch_offset(vehicle_filter_.update(body_imu), runtime_.pitch_offset_rad());
        const auto motor_fb = motors_.feedback(eval_now);
        const auto wheel_fb = wheels_.feedback(eval_now, motor_fb.left_iq_a, motor_fb.right_iq_a);
        const auto vehicle_state = estimator_.update(body_attitude, wheel_fb);
        latest_motor_cmd_ = step_motor_lifecycle(runtime_, motors_, vehicle_state, dt_s, eval_now,
                                                 permit_generation, emergency_latched);
        latest_body_imu_ = body_imu;
        latest_body_attitude_ = body_attitude;
        latest_motor_fb_ = motor_fb;
        latest_vehicle_state_ = vehicle_state;
        const float dt_us = dt_s > 0 ? (dt_s * 1000000.0f) : 0.0f;
        latest_slow_dt_us_ = dt_us >= 65535.0f ? 65535u : static_cast<std::uint16_t>(dt_us);
#if CONFIG_ROBOT_V4_BENCH_FOC
        report_foc_transitions();
#endif
        diagnostics_.published_us = now_us();
    }

    bool is_calibrating() const
    {
        return motors_.calibration_state() == CalibrationState::Running;
    }

    void resync_encoder_phases()
    {
        m0_.resync_status_phase();
        m1_.resync_status_phase();
    }

    void sample_bus_voltage()
    {
        std::uint16_t mv = 0;
        latest_bus_voltage_valid_ = bus_voltage_.read_mv(mv);
        latest_bus_voltage_mv_ = latest_bus_voltage_valid_ ? mv : 0;
#if CONFIG_ROBOT_V4_BENCH_FOC
        motors_.set_bus_voltage(static_cast<float>(latest_bus_voltage_mv_) * 0.001f,
                                latest_bus_voltage_valid_);
#endif
    }

#if CONFIG_ROBOT_V4_BENCH_FOC
    void post_foc_axis_notices() const
    {
        for (unsigned axis = 0; axis < 2; ++axis)
        {
            const auto cal = motors_.axis_calibration(axis);
            const auto diag = foc_stage_.axis_diagnostics(axis);
            char msg[128];
            std::snprintf(msg, sizeof(msg),
                          "foc_m%u dir=%d zero=%.4f align=%d pin=%d,%d g=%.1f,%.1f off=%.3f,%.3f\n",
                          axis, cal.sensor_direction, cal.zero_electric_angle_rad,
                          diag.align_result, diag.pin_a, diag.pin_b, diag.gain_a, diag.gain_b,
                          diag.offset_ia_v, diag.offset_ib_v);
            post_app_notice(msg);
        }
    }

    void report_foc_transitions()
    {
        const CalibrationState cur = motors_.calibration_state();
        if (last_cal_state_ == CalibrationState::Running && cur == CalibrationState::Ready)
        {
            post_foc_axis_notices();
        }
        else if (last_cal_state_ != CalibrationState::Failed && cur == CalibrationState::Failed)
        {
            const auto d0 = foc_stage_.axis_diagnostics(0);
            const auto d1 = foc_stage_.axis_diagnostics(1);
            const auto &df = (motors_.last_failure_axis() == 0) ? d0 : d1;
            char msg[128];
            std::snprintf(msg, sizeof(msg),
                          "foc_fail axis=%u code=%u moved=%.3f align=%d,%d p=%d,%d,%d "
                          "off0=%.3f,%.3f off1=%.3f,%.3f\n",
                          motors_.last_failure_axis(),
                          static_cast<unsigned>(motors_.last_failure()), motors_.last_moved_rad(),
                          d0.align_result, d1.align_result, df.pin_a, df.pin_b, df.pin_c,
                          d0.offset_ia_v, d0.offset_ib_v, d1.offset_ia_v, d1.offset_ib_v);
            post_app_notice(msg);
        }
        last_cal_state_ = cur;
    }

    void post_foc_status() const
    {
        if (motors_.calibration_state() == CalibrationState::Ready)
        {
            post_foc_axis_notices();
            return;
        }
        const auto d0 = foc_stage_.axis_diagnostics(0);
        const auto d1 = foc_stage_.axis_diagnostics(1);
        char msg[128];
        std::snprintf(
            msg, sizeof(msg), "foc_stat cal=%s m0_off=%.3f,%.3f m1_off=%.3f,%.3f fail=%u\n",
            calibration_state_name(motors_.calibration_state()), d0.offset_ia_v, d0.offset_ib_v,
            d1.offset_ia_v, d1.offset_ib_v, static_cast<unsigned>(motors_.last_failure()));
        post_app_notice(msg);
    }
#endif

    FastTelemetryFrame make_fast_telemetry(std::uint16_t boot_session, std::uint16_t sequence,
                                           TimeUs now) const
    {
        FastTelemetryFrame f;
        f.boot_session = boot_session;
        f.sequence = sequence;
        f.timestamp_us = now;

        const bool imu_valid = diagnostics_.imu_health.valid(now, display_max_age_us);
        const bool m0_valid = diagnostics_.encoders[0].health.valid(now, display_max_age_us);
        const bool m1_valid = diagnostics_.encoders[1].health.valid(now, display_max_age_us);
        const bool current_valid =
            motors_.calibration_state() != CalibrationState::Unavailable && latest_motor_fb_.valid;

        if (imu_valid)
        {
            f.flags |= fast_flags::kImuValid;
        }
        if (imu_valid && diagnostics_.attitude.valid)
        {
            f.flags |= fast_flags::kAttitudeValid;
        }
        if (latest_body_imu_.valid)
        {
            f.flags |= fast_flags::kBodyCalibrated;
        }
        if (m0_valid)
        {
            f.flags |= fast_flags::kM0Valid;
        }
        if (m1_valid)
        {
            f.flags |= fast_flags::kM1Valid;
        }
        if (latest_vehicle_state_.valid)
        {
            f.flags |= fast_flags::kVehicleStateValid;
        }
        if (latest_motor_cmd_.enabled)
        {
            f.flags |= fast_flags::kControlEnabled;
        }
        if (current_valid)
        {
            f.flags |= fast_flags::kMotorCurrentValid;
        }

        f.imu_age_us = age_u16(now, diagnostics_.imu_health.captured_us);
        const TimeUs m0_ok = diagnostics_.encoders[0].health.captured_us;
        const TimeUs m1_ok = diagnostics_.encoders[1].health.captured_us;
        const TimeUs oldest_enc = (m0_ok == 0 || m1_ok == 0) ? 0 : (m0_ok < m1_ok ? m0_ok : m1_ok);
        f.encoder_age_us = age_u16(now, oldest_enc);

        const auto &imu_src = latest_body_imu_.valid ? latest_body_imu_ : diagnostics_.imu;
        const auto &att_src =
            latest_body_attitude_.valid ? latest_body_attitude_ : diagnostics_.attitude;
        f.acceleration_mps2 = imu_src.acceleration_mps2;
        f.gyro_radps = imu_src.gyro_radps;
        f.roll_rad = att_src.roll_rad;
        f.pitch_rad = att_src.pitch_rad;
        f.m0_angle_rad = diagnostics_.encoders[0].angle_rad;
        f.m1_angle_rad = diagnostics_.encoders[1].angle_rad;
        f.m0_speed_radps = diagnostics_.encoders[0].speed_radps;
        f.m1_speed_radps = diagnostics_.encoders[1].speed_radps;
        f.position_m = latest_vehicle_state_.position_m;
        f.speed_mps = latest_vehicle_state_.speed_mps;
        f.left_torque_nm = latest_motor_cmd_.left_nm;
        f.right_torque_nm = latest_motor_cmd_.right_nm;
        f.left_iq_a = current_valid ? latest_motor_fb_.left_iq_a : 0.0f;
        f.right_iq_a = current_valid ? latest_motor_fb_.right_iq_a : 0.0f;
        return f;
    }

    SystemTelemetryFrame make_system_telemetry(std::uint16_t boot_session, std::uint16_t sequence,
                                               std::uint32_t telemetry_dropped, TimeUs now)
    {
        const auto snap = runtime_.snapshot(now);
        SystemTelemetryFrame s;
        s.boot_session = boot_session;
        s.sequence = sequence;
        s.timestamp_us = now;
        if (diagnostics_.buses_initialized)
        {
            s.flags |= sys_flags::kBusesInit;
        }
        if (diagnostics_.imu_endpoint_initialized)
        {
            s.flags |= sys_flags::kImuEndpointInit;
        }
        if (diagnostics_.m0_endpoint_initialized)
        {
            s.flags |= sys_flags::kM0EndpointInit;
        }
        if (diagnostics_.m1_endpoint_initialized)
        {
            s.flags |= sys_flags::kM1EndpointInit;
        }
        if (diagnostics_.imu_initialized)
        {
            s.flags |= sys_flags::kImuChipInit;
        }
        if (imu_conditioner_.calibrated())
        {
            s.flags |= sys_flags::kImuBiasCalibrated;
        }
        if (motors_.ready())
        {
            s.flags |= sys_flags::kMotorsReady;
        }
        if (latest_bus_voltage_valid_)
        {
            s.flags |= sys_flags::kBusVoltageValid;
        }
        s.mode = snap.mode;
        s.fault = snap.fault;
        s.owner = snap.owner;
        s.calibration = motors_.calibration_state();
        s.m0_magnet_status = diagnostics_.encoders[0].magnet_status;
        s.m1_magnet_status = diagnostics_.encoders[1].magnet_status;
        s.bus_voltage_mv = latest_bus_voltage_valid_ ? latest_bus_voltage_mv_ : 0;
        s.cmd_speed_mps = snap.reference.speed_mps;
        s.cmd_yaw_rate_radps = snap.reference.yaw_rate_radps;
        s.pitch_offset_rad = snap.pitch_offset_rad;
        s.slow_dt_us = latest_slow_dt_us_;
        s.imu_failures = diagnostics_.imu_health.failures;
        s.m0_failures = sat_u16(diagnostics_.encoders[0].health.failures);
        s.m1_failures = sat_u16(diagnostics_.encoders[1].health.failures);
        s.telemetry_dropped = telemetry_dropped;
        return s;
    }

    Runtime &runtime()
    {
        return runtime_;
    }

    const DiagnosticFrame &diagnostics() const
    {
        return diagnostics_;
    }

private:
#if CONFIG_ROBOT_CONTROLLER_LQR
    LqrController controller_{LqrConfig{}};
#else
    PidController controller_{PidConfig{}};
#endif
    // Zero motion limits, zero torque and an unconfigured strategy keep arm disabled.
    Runtime runtime_;
#if CONFIG_ROBOT_V4_BENCH_FOC
    V4SimpleFocStage foc_stage_;
    FocMotorAdapter motors_;
    CalibrationState last_cal_state_ = CalibrationState::Unavailable;
#else
    NullMotors motors_;
#endif
    V4Board board_;
    V4BusVoltage bus_voltage_;
    I2cRegisterIO imu_io_, m0_io_, m1_io_;
    Bmi160 bmi160_;
    As5600 m0_, m1_;
    // Diagnostic filter defaults, not a measured vehicle tuning profile.
    ImuConditioner imu_conditioner_;
    ComplementaryFilter diagnostic_filter_;
    ComplementaryFilter vehicle_filter_;
    WheelTracker wheels_;
    StateEstimator estimator_;
    DiagnosticFrame diagnostics_;
    ImuSample latest_body_imu_{};
    Attitude latest_body_attitude_{};
    WheelFeedback latest_motor_fb_{};
    RobotState latest_vehicle_state_{};
    MotorCommand latest_motor_cmd_{};
    std::uint16_t latest_slow_dt_us_ = 0;
    std::uint16_t latest_bus_voltage_mv_ = 0;
    bool latest_bus_voltage_valid_ = false;
};

static_assert(std::is_trivially_copyable<QueuedRequest>::value, "Queues copy values");
static_assert(std::is_trivially_copyable<DiagnosticFrame>::value,
              "Diagnostics cannot own pointers");
static_assert(std::is_trivially_copyable<FastTelemetryFrame>::value,
              "Fast telemetry cannot own pointers");
static_assert(std::is_trivially_copyable<SystemTelemetryFrame>::value,
              "System telemetry cannot own pointers");

void application_task(void *)
{
    Application app;
    app.initialize();
    auto wake = xTaskGetTickCount();
    unsigned overrun_streak = 0;
    LoopCadence cadence(slow_divider);
    cadence.seed(now_us());
    TimeUs last_diagnostic = 0;
    unsigned slow_tick = 0;
    std::uint16_t fast_seq = 0;
    std::uint16_t sys_seq = 0;
    std::uint32_t telemetry_dropped = 0;
    while (true)
    {
        const auto now = now_us();
        const auto slice = cadence.step(now);
        auto &runtime = app.runtime();
        const bool was_calibrating = app.is_calibrating();
        app.service_fast(now, emergency_stop.latched());
        const TimeUs after_fast = now_us();
        const bool cal_blocked = was_calibrating && after_fast > now && (after_fast - now) > 20000;
        if (slice.run_slow)
        {
            Request emergency;
            if (xQueueReceive(channels.emergency_request, &emergency, 0) == pdTRUE)
            {
                const CommandReply reply{runtime.handle(emergency, now), Action::Emergency};
                xQueueOverwrite(channels.emergency_reply, &reply);
            }
            for (unsigned i = 0; i < request_capacity; ++i)
            {
                QueuedRequest queued;
                if (xQueueReceive(channels.requests, &queued, 0) != pdTRUE)
                {
                    break;
                }
                const CommandReply reply{
                    runtime.handle_guarded(queued.request, now_us(), queued.generation,
                                           emergency_stop.generation(), emergency_stop.latched()),
                    queued.request.action};
                if (xQueueSend(channels.replies, &reply, 0) != pdTRUE)
                {
                    std::abort();
                }
#if CONFIG_ROBOT_V4_BENCH_FOC
                if (queued.request.action == Action::Status)
                {
                    app.post_foc_status();
                }
#endif
            }
            app.tick_slow(slice.slow_dt_s, emergency_stop.generation(), emergency_stop.latched());
            if (slow_tick % binary_system_divider == 1)
            {
                // Poll 5Hz bus ADC2 regardless of telemetry mode so 3S under-voltage protection
                // stays active in Text/Off modes, staggered onto an idle 3ms slow slice.
                app.sample_bus_voltage();
            }
            const auto tel_mode = runtime.telemetry_mode();
            if (tel_mode == TelemetryMode::Text)
            {
                const auto published = app.diagnostics().published_us;
                if (published - last_diagnostic >= 1000000)
                {
                    xQueueOverwrite(channels.diagnostics, &app.diagnostics());
                    last_diagnostic = published;
                }
            }
            else if (tel_mode == TelemetryMode::Binary)
            {
                const auto pub_now = now_us();
                if (slow_tick % binary_fast_divider == 0)
                {
                    const auto fast =
                        app.make_fast_telemetry(channels.boot_session, fast_seq++, pub_now);
                    if (xQueueSend(channels.fast_telemetry, &fast, 0) != pdTRUE)
                    {
                        ++telemetry_dropped;
                    }
                }
                if (slow_tick % binary_system_divider == 0)
                {
                    const auto sys = app.make_system_telemetry(channels.boot_session, sys_seq++,
                                                               telemetry_dropped, pub_now);
                    xQueueOverwrite(channels.system_telemetry, &sys);
                }
            }
            ++slow_tick;
        }
        // Re-anchor cadence after a blocking driverAlign() call (~2.2s) so the next slow tick
        // does not spuriously trip Fault::Timing, and re-align AS5600 0x0B phases to 3ms slices.
        if (cal_blocked)
        {
            app.resync_encoder_phases();
            cadence.seed(now_us());
            wake = xTaskGetTickCount();
            overrun_streak = 0;
        }
        // Allow a single isolated 1ms slip so the next slice absorbs a sub-ms tail
        // while keeping the 2ms + 3ms outer period locked to 5000us (200Hz); still
        // yield immediately on multi-tick (e.g. I2C timeout) or sustained overruns.
        const TickType_t slice_ticks =
            pdMS_TO_TICKS((!cal_blocked && slice.run_slow) ? slow_slice_ms : fast_period_ms);
        if (xTaskDelayUntil(&wake, slice_ticks) == pdTRUE)
        {
            overrun_streak = 0;
        }
        else
        {
            ++overrun_streak;
            if (overrun_streak > 1 || xTaskGetTickCount() != wake)
            {
                vTaskDelay(1);
                wake = xTaskGetTickCount();
                overrun_streak = 0;
            }
        }
    }
}
} // namespace

void start_app()
{
    esp_log_set_vprintf(discard_sdk_log);
    esp_log_level_set("*", ESP_LOG_NONE); // UART0 has one normal runtime writer.
    ESP_ERROR_CHECK(board_permit.initialize());
    channels.stop = &emergency_stop;
    channels.transport = &uart;
    channels.requests = xQueueCreate(request_capacity, sizeof(QueuedRequest));
    channels.replies = xQueueCreate(reply_capacity, sizeof(CommandReply));
    channels.reply_slots = xSemaphoreCreateCounting(reply_capacity, reply_capacity);
    channels.text = xQueueCreate(8, sizeof(TextFrame));
    channels.emergency_request = xQueueCreate(1, sizeof(Request));
    channels.emergency_reply = xQueueCreate(1, sizeof(CommandReply));
    channels.diagnostics = xQueueCreate(1, sizeof(DiagnosticFrame));
    channels.fast_telemetry = xQueueCreate(fast_telemetry_capacity, sizeof(FastTelemetryFrame));
    channels.system_telemetry = xQueueCreate(1, sizeof(SystemTelemetryFrame));
    channels.boot_session = static_cast<std::uint16_t>(esp_random() & 0xFFFFu) | 1u;
    ESP_ERROR_CHECK(channels.requests && channels.replies && channels.reply_slots &&
                            channels.text && channels.emergency_request &&
                            channels.emergency_reply && channels.diagnostics &&
                            channels.fast_telemetry && channels.system_telemetry
                        ? ESP_OK
                        : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(uart.initialize() ? ESP_OK : ESP_FAIL);
    start_console(channels);
    const auto created =
        xTaskCreatePinnedToCore(application_task, "robot_app", 8192, nullptr, 8, nullptr, 1);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
} // namespace robot
