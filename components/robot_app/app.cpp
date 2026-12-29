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
#include "robot/v4_output_permit.hpp"
#include "sdkconfig.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/task.h"
#include <cstdarg>
#include <cstdlib>
#include <type_traits>

namespace robot
{
namespace
{
constexpr unsigned fast_period_ms = 1; // 1ms fast slice (3 per 5ms outer frame).
constexpr unsigned slow_slice_ms = 2;  // 2ms slow slice covering dual-I2C + BMI160 (3*1+2=5ms).
constexpr unsigned slow_divider = 4;   // 4 encoder/FOC slices per 5ms (800Hz avg / 200Hz outer).
constexpr unsigned encoder_status_interval = 16; // 50Hz per-axis AS5600 magnet check.
constexpr unsigned m0_status_phase = 2;          // Checks on 2ms slow slices 4, 20, 36...
constexpr unsigned m1_status_phase = 10;         // Checks on 2ms slow slices 12, 28, 44...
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
constexpr RuntimeConfig diagnostic_runtime_config{{5000000, 0, 0},       0, 0, 0, 0,
                                                  default_telemetry_mode};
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
        : runtime_(controller_, diagnostic_runtime_config), bmi160_(imu_io_),
          m0_(m0_io_, encoder_status_interval, m0_status_phase),
          m1_(m1_io_, encoder_status_interval, m1_status_phase),
          imu_conditioner_(v4_imu_mount, default_imu_bias_config),
          diagnostic_filter_(diagnostic_filter_config), vehicle_filter_(diagnostic_filter_config),
          wheels_(diagnostic_axis_config, v4_wheel_mount), estimator_(v4_geometry)
    {
    }

    void initialize()
    {
        runtime_.start();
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
    }

    void service_fast(TimeUs now, bool emergency_latched)
    {
        if (emergency_latched)
        {
            motors_.disable();
            runtime_.emergency(now);
        }
        // Single-source 1kHz encoder acquisition feeds diagnostics, wheel tracking and MotorIO.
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
        diagnostics_.published_us = now_us();
    }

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
        // kBusVoltageValid remains 0 until a physical bus voltage divider is sampled.
        s.mode = snap.mode;
        s.fault = snap.fault;
        s.owner = snap.owner;
        s.calibration = motors_.calibration_state();
        s.m0_magnet_status = diagnostics_.encoders[0].magnet_status;
        s.m1_magnet_status = diagnostics_.encoders[1].magnet_status;
        s.bus_voltage_mv = 0;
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
    // Zero motion limits, zero state/timing validity limits, zero torque and an
    // unconfigured strategy make this diagnostic runtime unable to arm.
    Runtime runtime_;
    NullMotors motors_;
    V4Board board_;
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
    unsigned binary_tick = 0;
    std::uint16_t fast_seq = 0;
    std::uint16_t sys_seq = 0;
    std::uint32_t telemetry_dropped = 0;
    while (true)
    {
        const auto now = now_us();
        const auto slice = cadence.step(now);
        auto &runtime = app.runtime();
        app.service_fast(now, emergency_stop.latched());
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
            }
            app.tick_slow(slice.slow_dt_s, emergency_stop.generation(), emergency_stop.latched());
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
                if (binary_tick % binary_fast_divider == 0)
                {
                    const auto fast =
                        app.make_fast_telemetry(channels.boot_session, fast_seq++, pub_now);
                    if (xQueueSend(channels.fast_telemetry, &fast, 0) != pdTRUE)
                    {
                        ++telemetry_dropped;
                    }
                }
                if (binary_tick % binary_system_divider == 0)
                {
                    const auto sys = app.make_system_telemetry(channels.boot_session, sys_seq++,
                                                               telemetry_dropped, pub_now);
                    xQueueOverwrite(channels.system_telemetry, &sys);
                }
                ++binary_tick;
            }
        }
        // Allow a single isolated 1ms slip so the next slice absorbs a sub-ms tail
        // while keeping the 3*1ms + 1*2ms outer period locked to 5000us (200Hz); still
        // yield immediately on multi-tick (e.g. I2C timeout) or sustained overruns.
        const TickType_t slice_ticks =
            pdMS_TO_TICKS(slice.run_slow ? slow_slice_ms : fast_period_ms);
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
        xTaskCreatePinnedToCore(application_task, "robot_app", 6144, nullptr, 8, nullptr, 1);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
} // namespace robot
