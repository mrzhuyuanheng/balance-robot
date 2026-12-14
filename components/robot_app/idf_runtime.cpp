#include "robot/idf_app.hpp"
#include "robot/demo_robot.hpp"
#include "robot/idf_channels.hpp"
#include "robot/readonly_board.hpp"
#include "idf_sensor_registers.hpp"
#include "sdkconfig.h"
#include "esp_timer.h"
#include "esp_check.h"
#include "esp_log.h"
#include <cstdarg>
#include "freertos/task.h"
#include <cstdlib>
#include <type_traits>

namespace robot
{
namespace
{
// Demo scheduler only. Physical FOC/estimation periods have not been selected.
constexpr unsigned period_ms = 10;
constexpr unsigned request_capacity = 4;
constexpr unsigned reply_capacity = 8;
ConsoleChannels channels;
EmergencyStop emergency_stop(revoke_board_outputs, nullptr);

// UART0 belongs to the protocol after startup. Even expected I2C timeouts
// otherwise call the synchronous SDK logger from the application task.
int discard_sdk_log(const char *, va_list)
{
    return 0;
}

static_assert(std::is_trivially_copyable<QueuedRequest>::value, "FreeRTOS queues copy values");
static_assert(std::is_trivially_copyable<CommandReply>::value, "Replies cannot own pointers");

void application_task(void *argument)
{
    auto &channels = *static_cast<ConsoleChannels *>(argument);
    DemoRobot demo;
#if CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS
    IdfSensorRegisters registers;
    ReadonlySensors sensors(registers);
    const bool buses_initialized = registers.initialize();
    sensors.initialize_imu(); // Failure remains diagnostic-only; never enables output.
    TimeUs last_diagnostic_us = 0;
#endif
    auto last_wake = xTaskGetTickCount();
    TimeUs previous = static_cast<TimeUs>(esp_timer_get_time());
    while (true)
    {
        const auto now = static_cast<TimeUs>(esp_timer_get_time());
        const float dt_s = static_cast<float>(now - previous) * 1e-6f;
        previous = now;
        // RX may revoke during sensor I/O or blocked TX. Only this task owns
        // Runtime, and observes the sticky latch before any queued management.
        if (channels.stop->latched())
        {
            demo.emergency(now);
        }
        Request emergency_request;
        if (xQueueReceive(channels.emergency_request, &emergency_request, 0) == pdTRUE)
        {
            const CommandReply reply{demo.handle(emergency_request, now), Action::Emergency};
            xQueueOverwrite(channels.emergency_reply, &reply);
        }
        demo.tick(dt_s, now);

        // 每轮只处理有界数量的管理请求；应用任务不等待串口发送。
        for (unsigned count = 0; count < request_capacity; ++count)
        {
            QueuedRequest queued;
            if (xQueueReceive(channels.requests, &queued, 0) != pdTRUE)
            {
                break;
            }
            const CommandReply reply{
                demo.handle_guarded(queued.request, static_cast<TimeUs>(esp_timer_get_time()),
                                    queued.generation, channels.stop->generation(),
                                    channels.stop->latched()),
                queued.request.action};
            // 必须执行发送，不能把有副作用的操作放在可关闭的 assert 内。
            if (xQueueSend(channels.replies, &reply, 0) != pdTRUE)
            {
                std::abort(); // 已预留结果槽，失败代表内部额度不变量被破坏。
            }
        }
#if CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS
        sensors.poll();
        const auto published_us = registers.now();
        if (published_us - last_diagnostic_us >= 1000000)
        {
            const DiagnosticFrame diagnostic{sensors.snapshot(), published_us, buses_initialized};
            xQueueOverwrite(channels.diagnostics, &diagnostic);
            last_diagnostic_us = published_us;
        }
#endif
        // Diagnostic I2C failures may exceed the demo period. Never catch up
        // in a high-priority busy loop: RX must still get CPU time to revoke.
        if (xTaskDelayUntil(&last_wake, pdMS_TO_TICKS(period_ms)) == pdFALSE)
        {
            vTaskDelay(1);
            last_wake = xTaskGetTickCount();
        }
    }
}
} // namespace

void start_demo_app()
{
    // Suppress runtime SDK log writes before installing UART or starting tasks.
    // Driver failures remain visible in bounded diagnostic counters. ROM/panic
    // output is outside the normal protocol and is not intercepted here.
    esp_log_set_vprintf(discard_sdk_log);
    esp_log_level_set("*", ESP_LOG_NONE);
    // Board is forcibly disabled before any communication/application task.
    ESP_ERROR_CHECK(initialize_disabled_board());
    channels.stop = &emergency_stop;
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
    start_uart_console(channels);
    const auto created = xTaskCreate(application_task, "robot_app", 6144, &channels, 8, nullptr);
    ESP_ERROR_CHECK(created == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
} // namespace robot
