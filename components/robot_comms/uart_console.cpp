#include "robot/idf_channels.hpp"
#include "robot/line_buffer.hpp"
#include "robot/protocol.hpp"
#include "sdkconfig.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include <cstdio>
#include <cstring>

namespace robot
{
namespace
{
constexpr uart_port_t port = UART_NUM_0;

void send_text(const char *text)
{
    // Only this low-priority task may wait for UART TX buffer space.
    uart_write_bytes(port, text, std::strlen(text));
}

void post_text(ConsoleChannels &channels, const char *text)
{
    TextFrame frame;
    std::snprintf(frame.text, sizeof(frame.text), "%s", text);
    xQueueSend(channels.text, &frame, 0); // Notices may drop; never delays RX.
}

void send_reply(const CommandReply &reply)
{
    char frame[768];
    if (reply.action != Action::Emergency)
    {
        std::snprintf(frame, sizeof(frame), "accepted id=%lu\n",
                      static_cast<unsigned long>(reply.result.request_id));
        send_text(frame);
    }
    if (format_result(reply.result, frame, sizeof(frame)))
    {
        send_text(frame);
    }
    else
    {
        std::snprintf(frame, sizeof(frame), "result id=%lu failed reason=frame_size\n",
                      static_cast<unsigned long>(reply.result.request_id));
        send_text(frame);
    }
    if (reply.action == Action::Help)
    {
        send_text(help_text());
    }
}

void send_diagnostics(const DiagnosticFrame &frame)
{
    const auto &s = frame.sensors;
    // 100 ms is a diagnostics display age, NOT a balance safety threshold.
    constexpr TimeUs display_max_age_us = 100000;
    char text[768];
    std::snprintf(
        text, sizeof(text),
        "diag physical_outputs=disabled buses=%u imu_init=%u imu_valid=%u "
        "imu_us=%llu accel_mps2=%.5f,%.5f,%.5f gyro_radps=%.5f,%.5f,%.5f "
        "imu_errors=%lu m0_valid=%u m0_rad=%.6f m0_status=0x%02x m0_us=%llu m0_errors=%lu "
        "m1_valid=%u m1_rad=%.6f m1_status=0x%02x m1_us=%llu m1_errors=%lu "
        "coordinates=native calibration=none\n",
        static_cast<unsigned>(frame.buses_initialized), static_cast<unsigned>(s.imu_initialized),
        static_cast<unsigned>(
            s.imu_health.valid(static_cast<TimeUs>(esp_timer_get_time()), display_max_age_us)),
        static_cast<unsigned long long>(s.imu.captured_us),
        static_cast<double>(s.imu.acceleration_mps2.x),
        static_cast<double>(s.imu.acceleration_mps2.y),
        static_cast<double>(s.imu.acceleration_mps2.z), static_cast<double>(s.imu.gyro_radps.x),
        static_cast<double>(s.imu.gyro_radps.y), static_cast<double>(s.imu.gyro_radps.z),
        static_cast<unsigned long>(s.imu_health.failures),
        static_cast<unsigned>(s.encoders[0].health.valid(static_cast<TimeUs>(esp_timer_get_time()),
                                                         display_max_age_us)),
        static_cast<double>(s.encoders[0].angle_rad), s.encoders[0].magnet_status,
        static_cast<unsigned long long>(s.encoders[0].health.captured_us),
        static_cast<unsigned long>(s.encoders[0].health.failures),
        static_cast<unsigned>(s.encoders[1].health.valid(static_cast<TimeUs>(esp_timer_get_time()),
                                                         display_max_age_us)),
        static_cast<double>(s.encoders[1].angle_rad), s.encoders[1].magnet_status,
        static_cast<unsigned long long>(s.encoders[1].health.captured_us),
        static_cast<unsigned long>(s.encoders[1].health.failures));
    send_text(text);
}

void transmit_task(void *argument)
{
    auto &channels = *static_cast<ConsoleChannels *>(argument);
    send_text("\nevent demo=esp32 physical_outputs=disabled uart=115200\n");
#if CONFIG_ROBOT_V4_READONLY_DIAGNOSTICS
    send_text("event sensors=readonly coordinates=native calibration=none state=synthetic\n");
#endif
    send_text(help_text());
    while (true)
    {
        CommandReply reply;
        if (xQueueReceive(channels.emergency_reply, &reply, 0) == pdTRUE)
        {
            send_reply(reply);
        }
        // Bound work per iteration so notices and diagnostics cannot starve.
        for (unsigned i = 0; i < 8 && xQueueReceive(channels.replies, &reply, 0) == pdTRUE; ++i)
        {
            send_reply(reply);
            xSemaphoreGive(channels.reply_slots);
        }
        TextFrame notice;
        for (unsigned i = 0; i < 8 && xQueueReceive(channels.text, &notice, 0) == pdTRUE; ++i)
        {
            send_text(notice.text);
        }
        DiagnosticFrame diagnostics;
        if (xQueueReceive(channels.diagnostics, &diagnostics, 0) == pdTRUE)
        {
            send_diagnostics(diagnostics);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void receive_task(void *argument)
{
    auto &channels = *static_cast<ConsoleChannels *>(argument);
    QueueRequestSink sink(channels);
    LineBuffer<> lines;
    std::uint32_t id = 0;
    while (true)
    {
        std::uint8_t bytes[64];
        const int count = uart_read_bytes(port, bytes, sizeof(bytes), pdMS_TO_TICKS(10));
        for (int index = 0; index < count; ++index)
        {
            const auto event = lines.feed(static_cast<char>(bytes[index]));
            if (event == LineEvent::None)
            {
                continue;
            }
            // Even exhausted request ids must not disable the revoke path.
            const auto now = static_cast<TimeUs>(esp_timer_get_time());
            const bool exhausted = id == UINT32_MAX;
            if (!exhausted)
            {
                ++id;
            }
            const CommandContext context{Source::Serial, 1, id, id, now};
            const auto parsed = parse_request(lines.line(), context);
            char frame[128];
            if (event == LineEvent::Overflow)
            {
                std::snprintf(frame, sizeof(frame), "result id=%lu rejected reason=line_too_long\n",
                              static_cast<unsigned long>(id));
            }
            else if (parsed.ok && parsed.request.action == Action::Emergency)
            {
                sink.submit(parsed.request); // Revoke before any acknowledgment.
                continue;
            }
            else if (exhausted)
            {
                std::snprintf(frame, sizeof(frame), "result rejected reason=session_exhausted\n");
            }
            else if (!parsed.ok)
            {
                std::snprintf(frame, sizeof(frame), "result id=%lu rejected reason=%s\n",
                              static_cast<unsigned long>(id), parsed.error);
            }
            else if (!sink.submit(parsed.request))
            {
                std::snprintf(frame, sizeof(frame), "result id=%lu rejected reason=busy\n",
                              static_cast<unsigned long>(id));
            }
            else
            {
                continue; // Final applied/rejected reply is reserved; no lossy accepted notice.
            }
            post_text(channels, frame);
        }
    }
}

} // namespace

void start_uart_console(ConsoleChannels &channels)
{
    uart_config_t config = {};
    config.baud_rate = 115200;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_param_config(port, &config));
    ESP_ERROR_CHECK(uart_driver_install(port, 1024, 1024, 0, nullptr, 0));
    const auto tx = xTaskCreate(transmit_task, "robot_uart_tx", 4096, &channels, 2, nullptr);
    const auto rx = xTaskCreate(receive_task, "robot_uart_rx", 4096, &channels, 4, nullptr);
    ESP_ERROR_CHECK(tx == pdPASS && rx == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
} // namespace robot
