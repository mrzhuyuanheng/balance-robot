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
#include "sdkconfig.h"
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
constexpr unsigned fast_period_ms = 1; // 1kHz inner encoder/FOC slice on CPU1.
constexpr unsigned slow_divider = 5;   // 200Hz outer IMU/attitude/balance slice.
constexpr unsigned encoder_status_interval = 20;
constexpr unsigned m0_status_phase = 2; // Checks on 4,24,44... never colliding with 5,10,15...
constexpr unsigned m1_status_phase = 7;
constexpr unsigned request_capacity = 4;
constexpr unsigned reply_capacity = 8;
constexpr RuntimeConfig diagnostic_runtime_config{{5000000, 0, 0}, 0, 0, 0, 0};
constexpr ComplementaryConfig diagnostic_filter_config{0.5f, 0.1f};
// Stationary bias collection criteria (200 samples @ 200Hz = 1s); mount stays unconfigured.
constexpr ImuBiasConfig default_imu_bias_config{200, 0.15f, 8.5f, 11.0f, 0.08f};
// Diagnostic 1kHz encoder tracking parameters, not physical vehicle tuning constants.
constexpr AxisTrackerConfig diagnostic_axis_config{0.015f, 0.05f, 2.0f};
constexpr TimeUs display_max_age_us = 100000; // Display only, not vehicle safety.
ConsoleChannels channels;
EmergencyStop emergency_stop(revoke_board_outputs, nullptr);
UartTransport uart;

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
          imu_conditioner_(ImuMountConfig{}, default_imu_bias_config),
          diagnostic_filter_(diagnostic_filter_config), vehicle_filter_(diagnostic_filter_config),
          wheels_(diagnostic_axis_config, WheelMountConfig{}), estimator_(GeometryConfig{})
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
        diagnostics_.imu_endpoint_initialized = imu_endpoint && bmi160_.initialize();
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
        motors_.service(now);
    }

    void tick_slow(float dt_s, TimeUs now, std::uint32_t permit_generation, bool emergency_latched)
    {
        // BMI160 shares I2C0 with M0 AS5600 and runs serially on this same CPU1 task.
        diagnostics_.imu = bmi160_.read();
        diagnostics_.imu_initialized = bmi160_.initialized();
        diagnostics_.imu_health = bmi160_.health();
        auto filter_sample = diagnostics_.imu;
        filter_sample.valid = diagnostics_.imu_health.valid(now_us(), display_max_age_us);
        diagnostics_.attitude = diagnostic_filter_.update(filter_sample);
        // ImuMountConfig, WheelMountConfig and GeometryConfig remain configured=false
        // until physical IMU frame, wheel signs and rolling radius are verified on hardware.
        const auto body_imu = imu_conditioner_.update(filter_sample);
        const auto body_attitude =
            apply_pitch_offset(vehicle_filter_.update(body_imu), runtime_.pitch_offset_rad());
        const auto motor_fb = motors_.feedback(now);
        const auto wheel_fb = wheels_.feedback(now, motor_fb.left_iq_a, motor_fb.right_iq_a);
        const auto vehicle_state = estimator_.update(body_attitude, wheel_fb);
        step_motor_lifecycle(runtime_, motors_, vehicle_state, dt_s, now, permit_generation,
                             emergency_latched);
        diagnostics_.published_us = now_us();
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
};

static_assert(std::is_trivially_copyable<QueuedRequest>::value, "Queues copy values");
static_assert(std::is_trivially_copyable<DiagnosticFrame>::value,
              "Diagnostics cannot own pointers");

void application_task(void *)
{
    Application app;
    app.initialize();
    auto wake = xTaskGetTickCount();
    LoopCadence cadence(slow_divider);
    cadence.seed(now_us());
    TimeUs last_diagnostic = 0;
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
            app.tick_slow(slice.slow_dt_s, now, emergency_stop.generation(),
                          emergency_stop.latched());
#if CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS
            const auto published = app.diagnostics().published_us;
            if (published - last_diagnostic >= 1000000)
            {
                xQueueOverwrite(channels.diagnostics, &app.diagnostics());
                last_diagnostic = published;
            }
#else
            (void)last_diagnostic;
#endif
        }
        // A bus failure must not create high-priority catch-up loops starving RX.
        if (xTaskDelayUntil(&wake, pdMS_TO_TICKS(fast_period_ms)) == pdFALSE)
        {
            vTaskDelay(1);
            wake = xTaskGetTickCount();
        }
    }
}
} // namespace

void start_app()
{
    esp_log_set_vprintf(discard_sdk_log);
    esp_log_level_set("*", ESP_LOG_NONE); // UART0 has one normal runtime writer.
    ESP_ERROR_CHECK(initialize_disabled_board());
    channels.stop = &emergency_stop;
    channels.transport = &uart;
    channels.requests = xQueueCreate(request_capacity, sizeof(QueuedRequest));
    channels.replies = xQueueCreate(reply_capacity, sizeof(CommandReply));
    channels.reply_slots = xSemaphoreCreateCounting(reply_capacity, reply_capacity);
    channels.text = xQueueCreate(8, sizeof(TextFrame));
    channels.emergency_request = xQueueCreate(1, sizeof(Request));
    channels.emergency_reply = xQueueCreate(1, sizeof(CommandReply));
    channels.diagnostics = xQueueCreate(1, sizeof(DiagnosticFrame));
    ESP_ERROR_CHECK(channels.requests && channels.replies && channels.reply_slots &&
                            channels.text && channels.emergency_request &&
                            channels.emergency_reply && channels.diagnostics
                        ? ESP_OK
                        : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(uart.initialize() ? ESP_OK : ESP_FAIL);
    start_console(channels);
    const auto created =
        xTaskCreatePinnedToCore(application_task, "robot_app", 6144, nullptr, 8, nullptr, 1);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
} // namespace robot
